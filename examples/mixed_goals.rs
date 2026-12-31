//! cargo run --locked --release -p navmesh-rs --no-default-features --features std,detour --example mixed_goals
//!
//! Rotate one preparation budget among three destinations. Compare 96
//! concurrent requests with ordinary sliced A* after each world change.
//! Pass a different number of preparation units after -- to tune the slice.
#[cfg(feature = "detour")]
mod district;
#[cfg(feature = "detour")]
#[path = "mixed_goals/world.rs"]
mod world;

#[cfg(feature = "detour")]
mod workload {
    use super::world::{JOBS, MAX_LINKS, ROUTE_TURNS, World, percentile, stages};
    use navmesh_rs::detour::{
        GoalGuide, GoalGuideBuilder, NavMeshQuery, PathScheduler, PolyRef, Status,
    };
    use navmesh_rs::{Budget, Error};
    use std::{collections::VecDeque, sync::Arc, time::Instant};

    type Guides = Vec<Arc<GoalGuide>>;
    type Paths = Vec<Vec<PolyRef>>;

    // One builder per destination. They do not borrow the mesh, so each
    // could be stored across frames. Any intervening edit needs a restart.
    fn prepare(w: &World, old: &[Arc<GoalGuide>], units: u64) -> Result<Guides, Error> {
        let mut pending = VecDeque::with_capacity(w.goals.len());
        let mut ready = Vec::with_capacity(w.goals.len());
        let mut bytes = 0;
        let mut setup = 0;
        for (i, &(end, to)) in w.goals.iter().enumerate() {
            let time = Instant::now();
            let builder = match old.get(i) {
                None => GoalGuideBuilder::new(&w.mesh, end, &to, &w.filter, MAX_LINKS)?,
                Some(g) => GoalGuideBuilder::refresh(&w.mesh, g.clone(), &w.filter, MAX_LINKS)?,
            };
            setup += time.elapsed().as_nanos();
            bytes += builder.reserved_bytes();
            pending.push_back((i, builder));
        }
        let mut steps = Vec::new();
        let mut work = 0;
        let mut finish = 0;
        while let Some((i, mut builder)) = pending.pop_front() {
            let mut budget = Budget::new(units);
            let time = Instant::now();
            let state = builder.advance(&w.mesh, &mut budget)?;
            steps.push(time.elapsed().as_nanos());
            work += budget.used();
            assert!(budget.used() <= units);
            if state.is_done() {
                let time = Instant::now();
                let guide = Arc::new(builder.finish(&w.mesh)?);
                finish += time.elapsed().as_nanos();
                ready.push((i, guide));
            } else {
                assert_eq!(budget.used(), units);
                pending.push_back((i, builder));
            }
        }
        ready.sort_unstable_by_key(|(i, _)| *i);
        let guides: Guides = ready.into_iter().map(|(_, guide)| guide).collect();
        steps.sort_unstable();
        println!(
            "prepare units_per_step={units} steps={} total_units={work} reserved_bytes={bytes} tables_bytes={} reused={} expansions={} setup_ns={setup} advance_ns={} finish_ns={finish} step_p95_ns={} step_p99_ns={} step_max_ns={}",
            steps.len(),
            guides.iter().map(|g| g.table_bytes()).sum::<usize>(),
            guides.iter().map(|g| g.reused()).sum::<usize>(),
            guides.iter().map(|g| g.expansions()).sum::<usize>(),
            steps.iter().sum::<u128>(),
            percentile(&steps, 95),
            percentile(&steps, 99),
            percentile(&steps, 100)
        );
        Ok(guides)
    }

    fn routes(w: &World, guides: &[Arc<GoalGuide>], label: &str) -> Result<Paths, Error> {
        let mut paths = vec![Vec::new(); JOBS];
        let mut handles = Vec::with_capacity(JOBS);
        let mut jobs = PathScheduler::new(&w.mesh, JOBS, 1024)?;
        let time = Instant::now();
        for (i, &(start, from)) in w.starts.iter().enumerate() {
            let target = i % w.goals.len();
            let (end, to) = w.goals[target];
            handles.push(match guides.get(target) {
                None => jobs.submit(&w.mesh, start, end, &from, &to, &w.filter, w.revision)?,
                Some(g) => {
                    jobs.submit_to_goal(&w.mesh, start, end, &from, &to, &w.filter, w.revision, g)?
                }
            });
        }
        let submit = time.elapsed().as_nanos();
        let mut steps = Vec::new();
        let mut latency = Vec::with_capacity(JOBS);
        let mut turns = 0;
        let mut direct = 0;
        while jobs.pending() != 0 {
            let mut budget = Budget::new(ROUTE_TURNS);
            let time = Instant::now();
            let report = jobs.advance(&w.mesh, &w.filter, w.revision, &mut budget);
            steps.push(time.elapsed().as_nanos());
            assert_eq!(report.failed, 0);
            turns += report.turns;
            direct += report.goal_routes;
            while let Some(h) = jobs.next_ready() {
                let p = jobs.result(&w.mesh, w.revision, &h)?.ok_or(Error::Failed)?;
                assert_eq!(p.status, Status::OK);
                let i = handles.iter().position(|v| v == &h).ok_or(Error::Failed)?;
                paths[i].extend_from_slice(p.path);
                latency.push(steps.len() as u128);
                jobs.remove(&h)?;
            }
        }
        assert_eq!(direct, if guides.is_empty() { 0 } else { JOBS });
        assert_eq!(latency.len(), JOBS);
        steps.sort_unstable();
        println!(
            "{label} turns={turns} frames_p95={} frames_p99={} submit_ns={submit} advance_ns={} frame_p95_ns={} frame_p99_ns={} frame_max_ns={}",
            percentile(&latency, 95),
            percentile(&latency, 99),
            steps.iter().sum::<u128>(),
            percentile(&steps, 95),
            percentile(&steps, 99),
            percentile(&steps, 100)
        );
        Ok(paths)
    }

    fn compare(w: &World, old: &[Arc<GoalGuide>], units: u64) -> Result<Guides, Error> {
        let prepared = prepare(w, old, units)?;
        let mut eager = Vec::with_capacity(w.goals.len());
        let mut times = Vec::with_capacity(w.goals.len());
        for &(end, to) in &w.goals {
            let timer = Instant::now();
            eager.push(Arc::new(GoalGuide::new(&w.mesh, end, &to, &w.filter)?));
            times.push(timer.elapsed().as_nanos());
        }
        println!(
            "fresh_eager build_ns={} max_single_build_ns={}",
            times.iter().sum::<u128>(),
            times.iter().max().ok_or(Error::Failed)?
        );
        if !old.is_empty() {
            times.clear();
            for (prev, actual) in old.iter().zip(&prepared) {
                let timer = Instant::now();
                let result = Arc::new(prev.refresh(&w.mesh, &w.filter)?);
                times.push(timer.elapsed().as_nanos());
                assert_eq!(result.reused(), actual.reused());
                assert_eq!(result.expansions(), actual.expansions());
            }
            println!(
                "eager_refresh build_ns={} max_single_build_ns={}",
                times.iter().sum::<u128>(),
                times.iter().max().ok_or(Error::Failed)?
            );
        }
        let ordinary = routes(w, &[], "ordinary")?;
        let actual = routes(w, &prepared, "budgeted")?;
        assert_eq!(actual, routes(w, &eager, "fresh_eager")?);
        let q = NavMeshQuery::new(&w.mesh, 8)?;
        let mut before = 0.;
        let mut after = 0.;
        let mut higher = 0;
        for (i, &(start, from)) in w.starts.iter().enumerate() {
            let (end, to) = w.goals[i % w.goals.len()];
            let cost = |path: &[PolyRef]| {
                assert_eq!(path.first(), Some(&start));
                assert_eq!(path.last(), Some(&end));
                q.corridor_cost(path, &from, &to, &w.filter)
            };
            let x = cost(&ordinary[i])?;
            let y = cost(&actual[i])?;
            higher += usize::from(y > x + 0.0001);
            before += f64::from(x);
            after += f64::from(y);
        }
        println!(
            "cost ordinary={before:.3} budgeted={after:.3} higher={higher} eager_paths_matched={JOBS}"
        );
        assert_eq!(higher, 0);
        Ok(prepared)
    }

    pub fn run(units: u64) -> Result<(), Error> {
        let mut guides = Vec::new();
        stages(|w| {
            guides = compare(w, &guides, units)?;
            Ok(())
        })
    }
}

#[cfg(feature = "detour")]
fn main() -> Result<(), navmesh_rs::Error> {
    let units = std::env::args()
        .nth(1)
        .map_or(Some(1024), |s| s.parse::<u64>().ok())
        .filter(|&n| n > 0)
        .ok_or(navmesh_rs::Error::InvalidParameter(
            "positive preparation budget",
        ))?;
    workload::run(units)
}

#[cfg(not(feature = "detour"))]
fn main() {
    eprintln!("enable --features std,detour");
}
