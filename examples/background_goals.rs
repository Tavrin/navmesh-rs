//! cargo run --locked --release -p navmesh-rs --no-default-features --features std,detour --example background_goals
//!
//! Compare cold and warm routes on the mixed_goals grid. Give the first
//! requested trip an early turn, then rotate fairly. Time the entire
//! scheduler advance, including background construction and publication.
#[cfg(all(feature = "detour", any(unix, windows)))]
mod district;
#[cfg(all(feature = "detour", any(unix, windows)))]
#[path = "mixed_goals/world.rs"]
mod world;

#[cfg(all(feature = "detour", any(unix, windows)))]
mod workload {
    use super::world::{JOBS, MAX_LINKS, ROUTE_TURNS, World, percentile, stages};
    use cpu_time::ThreadTime;
    use navmesh_rs::detour::{
        GoalGuide, GoalGuideBuilder, NavMeshQuery, PathScheduler, PolyRef, Status,
    };
    use navmesh_rs::{Budget, Error};
    use std::sync::Arc;

    const QUANTUM: u16 = 256;
    const PREPARATION: u64 = 16_384;
    type Paths = Vec<Vec<PolyRef>>;
    type Tables = Vec<Arc<GoalGuide>>;

    #[derive(Clone, Copy)]
    enum Policy<'a> {
        Ordinary,
        Warm(&'a [Arc<GoalGuide>]),
        Background(&'a [Arc<GoalGuide>]),
    }

    fn burst(
        w: &World,
        method: Policy<'_>,
        label: &str,
        preparation: u64,
        late_boost: Option<bool>,
    ) -> Result<(Paths, Tables), Error> {
        let mut jobs = PathScheduler::new(&w.mesh, JOBS, 1024)?;
        jobs.set_quantum(QUANTUM)?;
        let mut init = 0;
        if let Policy::Background(old) = method {
            let time = ThreadTime::now();
            jobs.reserve_goal_slots(w.goals.len())?;
            for (slot, &(end, to)) in w.goals.iter().enumerate() {
                let builder = match old.get(slot) {
                    None => GoalGuideBuilder::new(&w.mesh, end, &to, &w.filter, MAX_LINKS)?,
                    Some(g) => GoalGuideBuilder::refresh(&w.mesh, g.clone(), &w.filter, MAX_LINKS)?,
                };
                jobs.prepare_goal(slot, builder)?;
            }
            init = time.elapsed().as_nanos();
        }
        let bytes = jobs.reserved_bytes();
        let mut paths = vec![Vec::new(); JOBS];
        let mut handles = Vec::with_capacity(JOBS);
        let timer = ThreadTime::now();
        let offset = usize::from(late_boost.is_some());
        for (i, &(start, from)) in w.starts.iter().enumerate().skip(offset) {
            let slot = i % w.goals.len();
            let (end, to) = w.goals[slot];
            handles.push(match method {
                Policy::Ordinary => {
                    jobs.submit(&w.mesh, start, end, &from, &to, &w.filter, w.revision)?
                }
                Policy::Warm(tables) => jobs.submit_to_goal(
                    &w.mesh,
                    start,
                    end,
                    &from,
                    &to,
                    &w.filter,
                    w.revision,
                    &tables[slot],
                )?,
                Policy::Background(_) => jobs.submit_to_goal_slot(
                    &w.mesh, start, end, &from, &to, &w.filter, w.revision, slot,
                )?,
            });
        }
        let mut submit = timer.elapsed().as_nanos();
        let mut first_request = 0;
        let mut first_table = 0;
        let mut last_table = 0;
        let mut completions = Vec::with_capacity(JOBS);
        let mut cpu = Vec::new();
        let mut path_units = 0;
        let mut guide_units = 0;
        let mut urgent_turns = 0;
        let mut adopted = 0;
        let mut direct = 0;
        let mut checks = 0;
        while jobs.pending() != 0 || jobs.pending_goals() != 0 {
            if let Some(boost) = late_boost.filter(|_| cpu.len() == 1) {
                // Trip zero arrives after a frame with 95 earlier submissions.
                assert!(jobs.pending() > 80 && jobs.pending_goals() == w.goals.len());
                let (start, from) = w.starts[0];
                let (end, to) = w.goals[0];
                let timer = ThreadTime::now();
                let h = jobs.submit_to_goal_slot(
                    &w.mesh, start, end, &from, &to, &w.filter, w.revision, 0,
                )?;
                if boost {
                    assert!(jobs.boost_urgent(&h, 256)?);
                }
                handles.push(h);
                submit += timer.elapsed().as_nanos();
            }
            let mut path_budget = Budget::new(ROUTE_TURNS);
            let mut guide_budget = Budget::new(preparation);
            let timer = ThreadTime::now();
            let frame = match method {
                Policy::Background(_) => jobs.advance_with_goals(
                    &w.mesh,
                    &w.filter,
                    w.revision,
                    &mut path_budget,
                    &mut guide_budget,
                ),
                _ => jobs.advance(&w.mesh, &w.filter, w.revision, &mut path_budget),
            };
            cpu.push(timer.elapsed().as_nanos());
            assert_eq!((frame.failed, frame.goals_failed), (0, 0));
            assert_eq!(
                (frame.turns, frame.goal_steps),
                (path_budget.used(), guide_budget.used())
            );
            assert_eq!(
                frame.turns,
                frame.expansions + frame.emitted + frame.goal_checks
            );
            path_units += frame.turns;
            urgent_turns += frame.urgent_turns;
            guide_units += frame.goal_steps;
            adopted += frame.goal_adoptions;
            checks += frame.goal_checks;
            direct += frame.goal_routes;
            if frame.goals_prepared != 0 {
                if first_table == 0 {
                    first_table = cpu.len();
                }
                last_table = cpu.len();
            }
            while let Some(h) = jobs.next_ready() {
                let p = jobs.result(&w.mesh, w.revision, &h)?.ok_or(Error::Failed)?;
                assert_eq!(p.status, Status::OK);
                let i = handles.iter().position(|v| v == &h).ok_or(Error::Failed)?;
                let i = (i + offset) % JOBS;
                if i == 0 {
                    first_request = cpu.len();
                }
                paths[i].extend_from_slice(p.path);
                completions.push(cpu.len() as u128);
                jobs.remove(&h)?;
            }
        }
        assert_eq!(completions.len(), JOBS);
        let mut tables = Vec::new();
        match method {
            Policy::Background(_) => {
                for slot in 0..w.goals.len() {
                    let table = jobs.prepared_goal(slot)?.ok_or(Error::Failed)?;
                    assert!(table.is_current(&w.mesh, &w.filter));
                    tables.push(table.clone());
                }
                assert!(first_request > offset);
                if late_boost != Some(false) {
                    assert!(first_request < first_table);
                }
                if late_boost == Some(true) {
                    assert!(urgent_turns > 0 && urgent_turns <= 256);
                    assert_eq!(first_request, 2);
                } else {
                    assert_eq!(urgent_turns, 0);
                }
                assert_eq!(direct, adopted);
            }
            Policy::Warm(_) => assert_eq!(direct, JOBS),
            Policy::Ordinary => assert_eq!(direct, 0),
        }
        cpu.sort_unstable();
        let advance = cpu.iter().sum::<u128>();
        println!(
            "policy={label} quantum={QUANTUM} prep_budget={preparation} trip_zero_arrival={offset} first_request={first_request} urgent_turns={urgent_turns} first_table={first_table} last_table={last_table} path_p95={} path_p99={} last_frame={} path_turns={path_units} guide_units={guide_units} checks={checks} adopted={adopted} direct={direct} init_ns={init} submit_ns={submit} advance_ns={advance} total_cpu_ns={} frame_cpu_p95_ns={} frame_cpu_p99_ns={} frame_cpu_max_ns={} reserved_bytes={bytes}",
            percentile(&completions, 95),
            percentile(&completions, 99),
            cpu.len(),
            init + submit + advance,
            percentile(&cpu, 95),
            percentile(&cpu, 99),
            percentile(&cpu, 100)
        );
        Ok((paths, tables))
    }

    fn quality(w: &World, ordinary: &Paths, warm: &Paths, actual: &Paths) -> Result<(), Error> {
        let q = NavMeshQuery::new(&w.mesh, 8)?;
        let mut sums = [0.; 3];
        let mut higher = 0;
        for (i, &(start, from)) in w.starts.iter().enumerate() {
            let (end, to) = w.goals[i % w.goals.len()];
            let cost = |path: &[PolyRef]| {
                assert_eq!(path.first(), Some(&start));
                assert_eq!(path.last(), Some(&end));
                q.corridor_cost(path, &from, &to, &w.filter)
            };
            assert!(actual[i] == ordinary[i] || actual[i] == warm[i]);
            let prices = [cost(&ordinary[i])?, cost(&warm[i])?, cost(&actual[i])?];
            higher += usize::from(prices[2] > prices[0] + 0.0001);
            for (sum, p) in sums.iter_mut().zip(prices) {
                *sum += f64::from(p);
            }
        }
        println!(
            "cost ordinary={:.3} warm={:.3} background={:.3} higher={higher}",
            sums[0], sums[1], sums[2]
        );
        assert_eq!(higher, 0);
        Ok(())
    }

    pub fn run() -> Result<(), Error> {
        let mut previous = Vec::new();
        stages(|w| {
            let (ordinary, _) = burst(w, Policy::Ordinary, "ordinary", 0, None)?;
            let timer = ThreadTime::now();
            let ready = w
                .goals
                .iter()
                .map(|&(end, to)| GoalGuide::new(&w.mesh, end, &to, &w.filter).map(Arc::new))
                .collect::<Result<Vec<_>, _>>()?;
            println!("warm_build_cpu_ns={}", timer.elapsed().as_nanos());
            let (warm, _) = burst(w, Policy::Warm(&ready), "warm", 0, None)?;
            let (cold, tables) = burst(w, Policy::Background(&[]), "cold", PREPARATION, None)?;
            quality(w, &ordinary, &warm, &cold)?;
            if !previous.is_empty() {
                let (refreshed, _) = burst(
                    w,
                    Policy::Background(&previous),
                    "refresh",
                    PREPARATION,
                    None,
                )?;
                quality(w, &ordinary, &warm, &refreshed)?;
            }
            // Smaller allowance for tight frames. Include the CPU used
            // by publication even if every path has already returned.
            let (slow, _) = burst(
                w,
                Policy::Background(&[]),
                "small_slices",
                PREPARATION / 4,
                None,
            )?;
            quality(w, &ordinary, &warm, &slow)?;
            if previous.is_empty() {
                for (label, boost) in [("late", false), ("late_urgent", true)] {
                    let (result, _) =
                        burst(w, Policy::Background(&[]), label, PREPARATION, Some(boost))?;
                    quality(w, &ordinary, &warm, &result)?;
                }
            }
            previous = tables;
            Ok(())
        })
    }
}

#[cfg(all(feature = "detour", any(unix, windows)))]
fn main() -> Result<(), navmesh_rs::Error> {
    workload::run()
}

#[cfg(not(all(feature = "detour", any(unix, windows))))]
fn main() {
    eprintln!("enable --features std,detour on Unix or Windows");
}
