//! cargo run --locked --release -p navmesh-rs --no-default-features --features std,detour --example shared_goal
//! Append -- --html routes.html for an offline comparison of every recorded trip.
//! Compare 128 distinct starts with one destination after a gate opens and
//! a road becomes cheaper. Measure table preparation separately from routing.
#[cfg(feature = "detour")]
mod district;

#[cfg(feature = "detour")]
mod workload {
    use super::district::{cell, new_mesh, reload};
    use navmesh_rs::detour::{
        DefaultFilter, GoalGuide, NavMesh, NavMeshQuery, PathScheduler, PolyRef, Status,
    };
    use navmesh_rs::{Budget, Error};
    use serde_json::{Value, json};
    use std::{sync::Arc, time::Instant};

    const JOBS: usize = 128;
    const BUDGET: u64 = 2048;
    const END: [f32; 3] = [63.5, 0., 24.5];
    const NODES: usize = 4096;
    type Paths = Vec<Vec<PolyRef>>;

    struct World {
        mesh: NavMesh,
        starts: Vec<(PolyRef, [f32; 3])>,
        end: PolyRef,
        filter: DefaultFilter,
        revision: u64,
    }

    fn percentile(sorted: &[u128], p: usize) -> u128 {
        sorted[(sorted.len() * p).div_ceil(100) - 1]
    }

    fn run(w: &World, name: &str, guide: Option<&Arc<GoalGuide>>) -> Result<(Paths, Value), Error> {
        let mut scheduler = PathScheduler::new(&w.mesh, JOBS, NODES)?;
        let mut handles = Vec::with_capacity(JOBS);
        let mut paths = vec![Vec::new(); JOBS];
        let timer = Instant::now();
        for &(start, from) in &w.starts {
            handles.push(match guide {
                Some(g) => scheduler
                    .submit_to_goal(&w.mesh, start, w.end, &from, &END, &w.filter, w.revision, g)?,
                None => {
                    scheduler.submit(&w.mesh, start, w.end, &from, &END, &w.filter, w.revision)?
                }
            });
        }
        let submit_us = timer.elapsed().as_micros();
        let mut elapsed = Vec::new();
        let mut latency = Vec::new();
        let mut turns = 0;
        let mut expanded = 0;
        let mut direct = 0;
        while scheduler.pending() != 0 {
            let mut budget = Budget::new(BUDGET);
            let timer = Instant::now();
            let frame = scheduler.advance(&w.mesh, &w.filter, w.revision, &mut budget);
            elapsed.push(timer.elapsed().as_micros());
            assert_eq!(frame.turns, budget.used());
            assert_eq!(frame.turns, frame.expansions + frame.emitted);
            turns += frame.turns;
            expanded += frame.expansions;
            direct += frame.goal_routes;
            while let Some(h) = scheduler.next_ready() {
                let output = scheduler
                    .result(&w.mesh, w.revision, &h)?
                    .ok_or(Error::Failed)?;
                assert_eq!(output.status, Status::OK);
                let i = handles.iter().position(|v| v == &h).ok_or(Error::Failed)?;
                paths[i].extend_from_slice(output.path);
                latency.push(elapsed.len() as u128);
                scheduler.remove(&h)?;
            }
        }
        assert_eq!(direct, if guide.is_some() { JOBS } else { 0 });
        assert_eq!(latency.len(), JOBS);
        elapsed.sort_unstable();
        println!(
            "{name} frames_p95={} frames_p99={} last={} turns={turns} expansions={expanded} direct={direct} scratch_bytes={} submit_us={submit_us} advance_us={} advance_p95_us={} advance_p99_us={}",
            percentile(&latency, 95),
            percentile(&latency, 99),
            elapsed.len(),
            scheduler.reserved_bytes(),
            elapsed.iter().sum::<u128>(),
            percentile(&elapsed, 95),
            percentile(&elapsed, 99)
        );
        let stats = json!({
            "p95": percentile(&latency, 95),
            "p99": percentile(&latency, 99),
            "submit": submit_us,
            "advance": elapsed.iter().sum::<u128>(),
            "advance95": percentile(&elapsed, 95),
            "advance99": percentile(&elapsed, 99),
            "turns": turns,
            "expanded": expanded,
        });
        Ok((paths, stats))
    }

    fn compare(
        w: &World,
        baseline: &Paths,
        candidate: &Paths,
        prior: Option<&Paths>,
        record: bool,
    ) -> Result<Value, Error> {
        let mut trips = Vec::new();
        let q = NavMeshQuery::new(&w.mesh, 8)?;
        let mut ordinary = 0.;
        let mut guided = 0.;
        let mut ratios = Vec::new();
        let mut shortcuts = 0;
        let mut higher = 0;
        for (i, &(start, from)) in w.starts.iter().enumerate() {
            let cost = |path: &[PolyRef]| {
                assert_eq!(path.first(), Some(&start));
                assert_eq!(path.last(), Some(&w.end));
                q.corridor_cost(path, &from, &END, &w.filter)
            };
            let x = cost(&baseline[i])?;
            let y = cost(&candidate[i])?;
            if record {
                let line = |path: &[PolyRef]| -> Result<_, Error> {
                    // Same directed midpoints as corridor_cost. Coordinates
                    // are in tenths of a unit on this axis-aligned grid.
                    let mut line = vec![[from[0] * 10., from[2] * 10.]];
                    for pair in path.windows(2) {
                        let (a, b) = q.portal_points(pair[0], pair[1])?;
                        line.push([(a[0] + b[0]) * 5., (a[2] + b[2]) * 5.]);
                    }
                    line.push([END[0] * 10., END[2] * 10.]);
                    Ok(line)
                };
                trips.push(json!({
                    "a":line(&baseline[i])?, "b":line(&candidate[i])?,
                    "costA":x, "costB":y
                }));
            }
            ordinary += f64::from(x);
            guided += f64::from(y);
            higher += usize::from(y > x + 0.0001);
            ratios.push(y / x);
            if let Some(old) = prior {
                shortcuts += usize::from(y + 0.0001 < cost(&old[i])?);
            }
        }
        ratios.sort_unstable_by(f32::total_cmp);
        println!(
            "  total_ordinary={ordinary:.3} total_guided={guided:.3} ratio_p95={:.6} ratio_max={:.6} higher={higher} cheaper_than_prior={shortcuts}",
            ratios[(JOBS * 95).div_ceil(100) - 1],
            ratios[JOBS - 1],
        );
        assert_eq!(higher, 0);
        if prior.is_some() {
            assert!(shortcuts > 0);
        }
        Ok(json!({
            "trips":trips, "costA":ordinary, "costB":guided,
            "higher":higher, "shortcuts":shortcuts,
        }))
    }

    pub fn bench(record: bool) -> Result<Value, Error> {
        let mut stages = Vec::new();
        let mut nav = new_mesh(4096)?;
        let mut grid = [[0; 64]; 48];
        for (z, row) in grid.iter_mut().enumerate() {
            for (x, r) in row.iter_mut().enumerate() {
                if (x == 20 && z != 6) || (x == 42 && z != 9 && z != 24) {
                    continue;
                }
                *r = cell(&mut nav, x as i32, z as i32)?;
                if z == 24 && (29..=54).contains(&x) {
                    nav.set_poly_area(*r, 1)?;
                } else if (10..=17).contains(&x) && z < 22 {
                    nav.set_poly_area(*r, 2)?;
                }
            }
        }
        // Reload a tile before the first snapshot to exercise restored refs.
        reload(&mut nav, grid[7][9])?;
        let mut w = World {
            mesh: nav,
            starts: (0..JOBS)
                .map(|i| {
                    let (x, z) = (i / 32, 8 + (i * 13) % 32);
                    (grid[z][x], [x as f32 + 0.5, 0., z as f32 + 0.5])
                })
                .collect(),
            end: grid[24][63],
            filter: DefaultFilter::default(),
            revision: 1,
        };
        w.filter.area_cost[1] = 4.;
        w.filter.area_cost[2] = 1.75;
        println!("64x48 jobs={JOBS} nodes={NODES} budget={BUDGET} quantum=1");
        let mut previous: Option<Arc<GoalGuide>> = None;
        let mut prior = None;
        for stage in ["closed", "opened", "discount"] {
            match stage {
                "opened" => {
                    grid[24][20] = cell(&mut w.mesh, 20, 24)?;
                }
                "discount" => {
                    w.filter.area_cost[1] = 0.5;
                    w.revision += 1;
                }
                _ => {}
            }
            let timer = Instant::now();
            let fresh = Arc::new(GoalGuide::new(&w.mesh, w.end, &END, &w.filter)?);
            let build_us = timer.elapsed().as_micros();
            println!(
                "{stage} build_us={} portals={} expansions={} bytes={}",
                build_us,
                fresh.portals(),
                fresh.expansions(),
                fresh.table_bytes()
            );
            let (baseline, a) = run(&w, "ordinary", None)?;
            let (rebuilt, mut b) = run(&w, "rebuilt", Some(&fresh))?;
            let mut setup_us = build_us;
            let guide = if let Some(old) = previous {
                let timer = Instant::now();
                let new = Arc::new(old.refresh(&w.mesh, &w.filter)?);
                setup_us = timer.elapsed().as_micros();
                println!(
                    "{stage} refresh_us={} reused={} expansions={}",
                    setup_us,
                    new.reused(),
                    new.expansions()
                );
                let (refreshed, stats) = run(&w, "refreshed", Some(&new))?;
                assert_eq!(rebuilt, refreshed);
                b = stats;
                new
            } else {
                fresh
            };
            let costs = compare(&w, &baseline, &rebuilt, prior.as_ref(), record)?;
            if record {
                let mut terrain = Vec::new();
                for (z, row) in grid.iter().enumerate() {
                    for (x, &r) in row.iter().enumerate() {
                        let area = if r == 0 {
                            -1
                        } else {
                            i32::from(w.mesh.tile_and_poly_by_ref(r)?.1.area())
                        };
                        if area != 0 {
                            terrain.push((x, z, area));
                        }
                    }
                }
                stages.push(json!({
                    "a": a, "b": b, "costs": costs, "terrain":terrain,
                    "prices": &w.filter.area_cost[..3],
                    "setup": setup_us, "build": build_us, "reused":guide.reused(),
                    "portals":guide.portals(), "expansions":guide.expansions(),
                    "bytes":guide.table_bytes()
                }));
            }
            previous = Some(guide);
            prior = Some(rebuilt);
        }
        Ok(json!({
            "stages":stages, "budget":BUDGET, "jobs":JOBS,
            "bits":navmesh_rs::detour::POLYREF_BITS,
            "optimized":!cfg!(debug_assertions)
        }))
    }
}

#[cfg(feature = "detour")]
fn main() -> Result<(), Box<dyn std::error::Error>> {
    use std::io::Write;
    let args: Vec<_> = std::env::args_os().skip(1).collect();
    let output = match args.as_slice() {
        [] => None,
        [flag, path] if flag == "--html" => Some(std::path::Path::new(path)),
        _ => return Err("Usage: shared_goal [--html OUTPUT.html]".into()),
    };
    let report = workload::bench(output.is_some()).map_err(|e| e.to_string())?;
    if let Some(path) = output {
        let html =
            include_str!("shared_goal/report.html").replace("__NAV_DATA__", &report.to_string());
        std::fs::File::create_new(path)?.write_all(html.as_bytes())?;
        println!("Saved {}", path.display());
    }
    Ok(())
}

#[cfg(not(feature = "detour"))]
fn main() {
    eprintln!("This example requires the detour feature.");
}
