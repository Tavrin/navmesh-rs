//! cargo run --release -p navmesh-rs --example path_frames --no-default-features --features std,detour
#[cfg(feature = "detour")]
mod district;

#[cfg(feature = "detour")]
mod workload {
    use super::district::{cell, new_mesh, reload};
    use navmesh_rs::detour::{
        DefaultFilter, NavMesh, NavMeshQuery, PathScheduler, PolyRef, Status,
    };
    use navmesh_rs::{Budget, Error};
    use std::{collections::HashMap, time::Instant};

    const BURSTS: usize = 6;
    const JOBS: usize = 48;
    const NODES: usize = 768;
    const INITIAL_TURNS: u64 = 192;

    struct Route {
        start: PolyRef,
        end: PolyRef,
        from: [f32; 3],
        to: [f32; 3],
        status: Status,
        path: Vec<PolyRef>,
    }

    fn reference(
        nav: &NavMesh,
        start: PolyRef,
        end: PolyRef,
        from: [f32; 3],
        to: [f32; 3],
    ) -> Result<Route, Error> {
        let filter = DefaultFilter::default();
        let mut query = NavMeshQuery::new(nav, NODES)?;
        let mut state = query.init_sliced_find_path(start, end, &from, &to, &filter, 0)?;
        while state.is_in_progress() {
            state = query.update_sliced_find_path(NODES, &filter)?.0;
        }
        let mut path = Vec::new();
        let status = query.finalize_sliced_find_path(&filter, &mut path, NODES + 1)?;
        assert_eq!(status, Status::OK);
        Ok(Route {
            start,
            end,
            from,
            to,
            status,
            path,
        })
    }

    fn distribution(label: &str, values: &mut [u128], scale: f64) {
        values.sort_unstable();
        let at = |p: usize| values[(p * values.len()).div_ceil(100) - 1] as f64 / scale;
        println!(
            "{label} p50={:.2} p95={:.2} p99={:.2} max={:.2}",
            at(50),
            at(95),
            at(99),
            at(100)
        );
    }

    pub fn run(streaming: bool, turns: u64) -> Result<(), Error> {
        let mut nav = new_mesh(1024)?;
        let mut grid = [[0; 32]; 24];
        // Alternating gaps between blocks force long routes with several turns.
        for (z, row) in grid.iter_mut().enumerate() {
            for (x, r) in row.iter_mut().enumerate() {
                let opening = if x % 12 == 5 { 2..6 } else { 18..22 };
                if x % 6 != 5 || opening.contains(&z) {
                    *r = cell(&mut nav, x as i32, z as i32)?;
                }
            }
        }
        let mut side = [0; 16];
        for (x, r) in side.iter_mut().enumerate() {
            *r = cell(&mut nav, x as i32, 30)?;
        }
        let spare = cell(&mut nav, 0, 34)?;
        let mut scheduler = PathScheduler::new(&nav, JOBS, NODES)?;
        let filter = DefaultFilter::default();
        let mut times = Vec::new();
        let mut submission = Vec::new();
        let mut latency = Vec::new();
        let mut total = 0;
        let mut peak = 0;
        let mut emitted = 0;
        let mut expanded = 0;
        let mut cancelled = 0;
        let mut invalidated = 0;
        let mut reloads = 0;
        for burst in 0..BURSTS {
            // Compute ordinary sliced A* baselines outside the measurement.
            let mut routes = vec![reference(
                &nav,
                side[0],
                side[15],
                [0.5, 0., 30.5],
                [15.5, 0., 30.5],
            )?];
            for i in 1..JOBS {
                let a = (burst * 7 + i * 11) % grid.len();
                let b = (burst * 13 + i * 5) % grid.len();
                let left = (grid[a][0], [0.5, 0., a as f32 + 0.5]);
                let right = (grid[b][31], [31.5, 0., b as f32 + 0.5]);
                let (from, to) = if i.is_multiple_of(2) {
                    (left, right)
                } else {
                    (right, left)
                };
                routes.push(reference(&nav, from.0, to.0, from.1, to.1)?);
            }
            let mut handles = Vec::with_capacity(JOBS);
            let start = Instant::now();
            for r in &routes {
                handles.push(scheduler.submit(&nav, r.start, r.end, &r.from, &r.to, &filter, 0)?);
            }
            submission.push(start.elapsed().as_nanos());
            let lookup: HashMap<_, _> = handles.iter().cloned().zip(0..).collect();
            let mut frame = 0usize;
            while scheduler.pending() != 0 {
                if frame == 1 {
                    for id in &handles[1..3] {
                        scheduler.remove(id)?;
                        cancelled += 1;
                    }
                    if streaming {
                        // Already reached by the first job. Exact reload still
                        // invalidates the search even though the salt survives.
                        reload(&mut nav, side[1])?;
                        reloads += 1;
                    }
                }
                if streaming && frame.is_multiple_of(4) {
                    reload(&mut nav, spare)?;
                    reloads += 1;
                }
                // Begin each burst with the same four turns per job. This
                // makes the cancellations and touched-tile edit comparable
                // even if the next frame could finish the short route.
                let mut budget = Budget::new(if frame == 0 { INITIAL_TURNS } else { turns });
                let start = Instant::now();
                let step = scheduler.advance(&nav, &filter, 0, &mut budget);
                times.push(start.elapsed().as_nanos());
                assert_eq!(step.turns, budget.used());
                assert!(step.turns <= budget.limit());
                assert_eq!(
                    step.turns,
                    step.expansions + step.emitted + step.border_checks + step.failed as u64
                );
                total += step.turns;
                peak = peak.max(step.turns);
                expanded += step.expansions;
                emitted += step.emitted;
                frame += 1;
                assert!(frame < 10_000);
                while let Some(id) = scheduler.next_ready() {
                    let i: usize = lookup[&id];
                    let result = scheduler.result(&nav, 0, &id);
                    if streaming && i == 0 {
                        assert_eq!(result, Err(Error::MeshChanged));
                        invalidated += 1;
                    } else {
                        let route = result?.ok_or(Error::Failed)?;
                        assert_eq!(route.status, routes[i].status);
                        assert_eq!(route.path, routes[i].path);
                        latency.push(frame as u128);
                    }
                    scheduler.remove(&id)?;
                }
            }
        }
        let matched = latency.len();
        assert_eq!(matched + invalidated + cancelled, BURSTS * JOBS);
        assert_eq!(cancelled, 2 * BURSTS);
        assert_eq!(invalidated, if streaming { BURSTS } else { 0 });
        println!(
            "streaming={streaming} bursts={BURSTS} jobs_per_burst={JOBS} frames={} reloads={reloads} cancelled={cancelled} stale={invalidated} matched={matched}",
            times.len()
        );
        println!(
            "turns={total} expansions={expanded} emitted={emitted} peak_turns={peak} budget={turns}"
        );
        distribution("advance_us", &mut times, 1000.);
        distribution("submit_burst_us", &mut submission, 1000.);
        distribution("frames_to_result", &mut latency, 1.);
        Ok(())
    }
}

#[cfg(feature = "detour")]
fn main() -> Result<(), navmesh_rs::Error> {
    for turns in [192, 768, 3072] {
        workload::run(false, turns)?;
        workload::run(true, turns)?;
    }
    Ok(())
}

#[cfg(not(feature = "detour"))]
fn main() {
    eprintln!("This example requires the detour feature.");
}
