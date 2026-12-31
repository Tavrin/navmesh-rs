//! cargo run --release -p navmesh-rs --no-default-features --features std,detour --example streaming_routes
//! A deterministic work comparison. Timings include submission and advance
//! separately. Setup, edits, consuming paths and cross-checks are untimed.
#[cfg(feature = "detour")]
mod district;

#[cfg(feature = "detour")]
mod workload {
    use super::district::{cell, new_mesh, reload};
    use navmesh_rs::detour::{
        DefaultFilter, NavMesh, NavMeshQuery, PathFrame, PathScheduler, PolyRef, QueryFilter,
        RouteGuide, Status,
    };
    use navmesh_rs::{Budget, Error};
    use std::{collections::HashMap, sync::Arc, time::Instant};

    const WIDTH: usize = 64;
    const HEIGHT: usize = 48;
    const ROUTES: usize = 128;
    const JOBS: usize = ROUTES + 3; // two cancellations and one stale control
    const TURNS: u64 = 2048;
    const QUANTUM: u16 = 2048;
    const NODES: usize = 4096;
    type Corridor = Vec<PolyRef>;

    enum Policy<'a> {
        Ordinary,
        Guided,
        Borrowed(&'a [Corridor]),
        Owned(Vec<Corridor>),
    }

    struct Trip {
        start: PolyRef,
        end: PolyRef,
        a: [f32; 3],
        b: [f32; 3],
    }

    struct World {
        nav: NavMesh,
        trips: Vec<Trip>,
        touched: PolyRef,
        spare: PolyRef,
        gate: PolyRef,
        grid: [[PolyRef; WIDTH]; HEIGHT],
        landmarks: [PolyRef; 8],
    }

    fn world() -> Result<World, Error> {
        let mut nav = new_mesh(4096)?;
        let mut grid = [[0; WIDTH]; HEIGHT];
        for (z, row) in grid.iter_mut().enumerate() {
            for (x, r) in row.iter_mut().enumerate() {
                // Outer walls admit traffic near either edge of the map.
                // Two inner walls funnel it through the central district.
                let open = match x {
                    7 | 56 => (6..10).contains(&z) || (38..42).contains(&z),
                    22 | 41 => (22..26).contains(&z),
                    _ => true,
                };
                if open {
                    *r = cell(&mut nav, x as i32, z as i32)?;
                }
            }
        }
        let mut trips = Vec::with_capacity(JOBS);
        let mut side = [0; 8];
        for (x, r) in side.iter_mut().enumerate() {
            *r = cell(&mut nav, x as i32, 60)?;
        }
        for _ in 0..3 {
            trips.push(Trip {
                start: side[0],
                end: side[7],
                a: [0.5, 0., 60.5],
                b: [7.5, 0., 60.5],
            });
        }
        for i in 0..ROUTES {
            let z = (i * 7) % HEIGHT;
            let w = (i * 13 + i / HEIGHT) % HEIGHT;
            let (x, y) = if i.is_multiple_of(2) {
                (0, WIDTH - 1)
            } else {
                (WIDTH - 1, 0)
            };
            trips.push(Trip {
                start: grid[z][x],
                end: grid[w][y],
                a: [x as f32 + 0.5, 0., z as f32 + 0.5],
                b: [y as f32 + 0.5, 0., w as f32 + 0.5],
            });
        }
        let spare = cell(&mut nav, 0, 65)?;
        Ok(World {
            nav,
            trips,
            touched: side[1],
            spare,
            gate: grid[22][31],
            landmarks: [
                grid[0][0],
                grid[HEIGHT - 1][0],
                grid[0][WIDTH - 1],
                grid[HEIGHT - 1][WIDTH - 1],
                grid[HEIGHT / 2][0],
                grid[HEIGHT / 2][WIDTH - 1],
                grid[0][WIDTH / 2],
                grid[HEIGHT - 1][WIDTH / 2],
            ],
            grid,
        })
    }

    #[derive(Default)]
    struct Trial {
        frames: Vec<u128>,
        latency: Vec<u128>,
        peak: u64,
        work: PathFrame,
    }

    impl Trial {
        fn account(&mut self, s: PathFrame, b: &Budget, elapsed: u128) {
            assert_eq!(s.turns, b.used());
            assert!(s.turns <= b.limit());
            assert_eq!(
                s.turns,
                s.expansions
                    + s.emitted
                    + s.border_checks
                    + s.failed as u64
                    + s.hint_checks
                    + s.repair_steps
                    + s.guide_resets
                    + s.preparation_steps
            );
            self.frames.push(elapsed);
            self.peak = self.peak.max(s.turns);
            let w = &mut self.work;
            w.turns += s.turns;
            w.expansions += s.expansions;
            w.guided_expansions += s.guided_expansions;
            w.guide_fallbacks += s.guide_fallbacks;
            w.guide_resets += s.guide_resets;
            w.preparation_steps += s.preparation_steps;
            w.border_checks += s.border_checks;
            w.emitted += s.emitted;
            w.hint_checks += s.hint_checks;
            w.repair_steps += s.repair_steps;
            w.revalidated += s.revalidated;
            w.repaired += s.repaired;
            w.fallbacks += s.fallbacks;
            w.failed += s.failed;
            w.completed += s.completed;
        }

        fn report(mut self, label: &str, quantum: u16, submit: u128, reloads: usize) {
            assert_eq!((self.work.failed, self.work.completed), (1, ROUTES));
            assert_eq!(self.latency.len(), ROUTES);
            let advance_ns: u128 = self.frames.iter().sum();
            let total_us = (submit + advance_ns) as f64 / 1000.;
            println!(
                "{label} quantum={quantum} frames={} first_full_frame={} peak_turns={} reloads={reloads} stale=1 cancelled=2",
                self.frames.len(),
                self.latency[0],
                self.peak
            );
            println!("  {:?}", self.work);
            println!(
                "  submit_us={:.2} sum_advance_us={:.2} submit_plus_advance_us={total_us:.2}",
                submit as f64 / 1000.,
                advance_ns as f64 / 1000.
            );
            for (unit, samples, divisor) in [
                ("advance_us", &mut self.frames, 1000.),
                ("frames_to_full", &mut self.latency, 1.),
            ] {
                samples.sort_unstable();
                let p = |n: usize| samples[(samples.len() * n).div_ceil(100) - 1] as f64 / divisor;
                println!(
                    "  {unit} p50={:.2} p95={:.2} p99={:.2} max={:.2}",
                    p(50),
                    p(95),
                    p(99),
                    p(100)
                );
            }
        }
    }

    fn run(
        world: &mut World,
        label: &str,
        quantum: u16,
        mut policy: Policy,
    ) -> Result<Vec<Corridor>, Error> {
        let nav = &mut world.nav;
        let f = DefaultFilter::default();
        let mut queue = PathScheduler::new(nav, JOBS, NODES)?;
        let mut paths = vec![Vec::new(); ROUTES];
        let mut handles = Vec::with_capacity(JOBS);
        let mut trial = Trial::default();
        let setup = Instant::now();
        let guide = if matches!(policy, Policy::Guided) {
            Some(Arc::new(RouteGuide::new(nav, &world.landmarks, 1.)?))
        } else {
            None
        };
        if let Policy::Owned(ref owned) = policy {
            queue.reserve_owned_repairs(owned.iter().map(Vec::len).max().ok_or(Error::Failed)?)?;
        }
        let setup_ns = setup.elapsed().as_nanos();
        let start = Instant::now();
        for (i, t) in world.trips.iter().enumerate() {
            handles.push(match &mut policy {
                Policy::Guided if i >= 3 => queue.submit_guided(
                    nav,
                    t.start,
                    t.end,
                    &t.a,
                    &t.b,
                    &f,
                    0,
                    guide.as_ref().ok_or(Error::Failed)?,
                )?,
                Policy::Owned(previous) if i >= 3 => queue.submit_repair_owned(
                    nav,
                    t.start,
                    t.end,
                    &t.a,
                    &t.b,
                    &f,
                    0,
                    std::mem::take(&mut previous[i - 3]),
                )?,
                Policy::Borrowed(previous) if i >= 3 => {
                    queue.submit_repair(nav, t.start, t.end, &t.a, &t.b, &f, 0, &previous[i - 3])?
                }
                _ => queue.submit(nav, t.start, t.end, &t.a, &t.b, &f, 0)?,
            });
        }
        let submit = start.elapsed().as_nanos();
        let scratch = queue.reserved_bytes();
        let mut expansions = [0; ROUTES];
        let mut completion = [0; ROUTES];
        let index: HashMap<_, _> = handles.iter().cloned().zip(0..).collect();
        let mut reloads = 0;
        while queue.pending() != 0 {
            let frame = trial.frames.len();
            // Give every job exactly one turn before any edit in all modes.
            if frame == 1 {
                queue.remove(&handles[1])?;
                queue.remove(&handles[2])?;
                reload(nav, world.touched)?;
                reloads += 1;
                queue.set_quantum(quantum)?;
            }
            // Same unrelated edits in every run, even when repair is much faster.
            if (1..=4).contains(&frame) {
                reload(nav, world.spare)?;
                reloads += 1;
            }
            let mut b = Budget::new(if frame == 0 { JOBS as u64 } else { TURNS });
            let start = Instant::now();
            let s = queue.advance(nav, &f, 0, &mut b);
            trial.account(s, &b, start.elapsed().as_nanos());
            while let Some(h) = queue.next_ready() {
                let i = index[&h];
                let result = queue.result(nav, 0, &h);
                if i == 0 {
                    assert_eq!(result, Err(Error::MeshChanged));
                } else {
                    let path = result?.ok_or(Error::Failed)?;
                    assert_eq!(path.status, Status::OK);
                    paths[i - 3].extend_from_slice(path.path);
                    expansions[i - 3] = queue.expansions(&h)?;
                    completion[i - 3] = trial.frames.len();
                    trial.latency.push(trial.frames.len() as u128);
                }
                queue.remove(&h)?;
            }
        }
        assert_eq!(reloads, 5);
        if matches!(policy, Policy::Borrowed(_) | Policy::Owned(_)) {
            let s = &trial.work;
            assert_eq!(s.revalidated + s.repaired + s.fallbacks, ROUTES);
            assert!(s.repaired > 0 && s.revalidated > 0);
        }
        // A repaired path may differ from fresh A*. Check the actual output.
        let q = NavMeshQuery::new(nav, NODES)?;
        for (t, path) in world.trips[3..].iter().zip(&paths) {
            assert_eq!(path.first(), Some(&t.start));
            assert_eq!(path.last(), Some(&t.end));
            for &r in path {
                let (tile, poly) = nav.tile_and_poly_by_ref(r)?;
                assert!(f.pass_filter(r, tile, poly));
            }
            for step in path.windows(2) {
                q.portal_points(step[0], step[1])?;
            }
        }
        trial.report(label, quantum, submit, reloads);
        println!(
            "  scratch_bytes={scratch} setup_us={:.2} guide_bytes={} guide_tile_visits={}",
            setup_ns as f64 / 1000.,
            guide.as_ref().map_or(0, |g| g.table_bytes()),
            guide.as_ref().map_or(0, |g| g.tile_visits())
        );
        // Group by endpoint reuse, side and distance; omit control jobs.
        let mut groups = std::collections::BTreeMap::new();
        for (i, t) in world.trips[3..].iter().enumerate() {
            let shared = world.trips[3..].iter().filter(|v| v.end == t.end).count() > 1;
            let west = t.a[0] < WIDTH as f32 * 0.5;
            let short = (t.a[0] - t.b[0]).abs() < 8.;
            let (total, frames) = groups
                .entry((shared, west, short))
                .or_insert((0_u64, Vec::new()));
            *total += expansions[i];
            frames.push(completion[i]);
        }
        for ((shared, west, short), (total, mut frames)) in groups {
            frames.sort_unstable();
            let n = frames.len();
            println!(
                "  shared_goal={shared} west_start={west} short={short} jobs={n} expansions={total} p95={} last={}",
                frames[(n * 95).div_ceil(100) - 1],
                frames[n - 1]
            );
        }
        Ok(paths)
    }

    fn compare_costs(w: &World, label: &str, a: &[Corridor], b: &[Corridor]) -> Result<(), Error> {
        let q = NavMeshQuery::new(&w.nav, NODES)?;
        let f = DefaultFilter::default();
        let mut costs = [0_f64; 2];
        let mut higher = 0;
        let mut ratios = Vec::new();
        for (trip, (pa, pb)) in w.trips[3..].iter().zip(a.iter().zip(b)) {
            let x = q.corridor_cost(pa, &trip.a, &trip.b, &f)?;
            let y = q.corridor_cost(pb, &trip.a, &trip.b, &f)?;
            costs[0] += f64::from(x);
            costs[1] += f64::from(y);
            higher += usize::from(y > x + 1e-4);
            ratios.push(y / x);
        }
        ratios.sort_unstable_by(f32::total_cmp);
        println!(
            "cost {label} ordinary={:.3} candidate={:.3} higher={higher} ratio_p95={:.4} ratio_max={:.4}",
            costs[0],
            costs[1],
            ratios[(ROUTES * 95).div_ceil(100) - 1],
            ratios[ROUTES - 1]
        );
        Ok(())
    }

    pub fn compare() -> Result<(), Error> {
        let mut w = world()?;
        println!(
            "grid={WIDTH}x{HEIGHT} jobs={JOBS} nodes_per_job={NODES} first_budget={JOBS} later_budget={TURNS}"
        );
        let old = run(&mut w, "initial_fair", 1, Policy::Ordinary)?;
        assert_eq!(
            run(&mut w, "initial_batched", QUANTUM, Policy::Ordinary)?,
            old
        );
        let guided = run(&mut w, "initial_guided", QUANTUM, Policy::Guided)?;
        compare_costs(&w, "initial_guided", &old, &guided)?;
        let affected = old.iter().filter(|p| p.contains(&w.gate)).count();
        w.nav.unload_tile(w.gate)?;
        let fresh = run(&mut w, "edited_full_fair", 1, Policy::Ordinary)?;
        assert_eq!(
            run(&mut w, "edited_full_batched", QUANTUM, Policy::Ordinary)?,
            fresh
        );
        let repaired = run(
            &mut w,
            "edited_hint_batched",
            QUANTUM,
            Policy::Borrowed(&old),
        )?;
        let owned = run(&mut w, "edited_owned", QUANTUM, Policy::Owned(old))?;
        assert_eq!(owned, repaired);
        compare_costs(&w, "repair", &fresh, &owned)?;
        let guided = run(&mut w, "edited_guided", QUANTUM, Policy::Guided)?;
        compare_costs(&w, "edited_guided", &fresh, &guided)?;
        let pairs = repaired.iter().zip(&fresh);
        let same = pairs.clone().filter(|(a, b)| a == b).count();
        let max_extra = pairs
            .map(|(a, b)| a.len() as i32 - b.len() as i32)
            .max()
            .ok_or(Error::Failed)?;
        let total = |v: &[Corridor]| v.iter().map(Vec::len).sum::<usize>();
        println!(
            "affected={affected} full_parity={ROUTES} hint_equal_to_fresh={same} fresh_refs={} hint_refs={} max_extra_refs={max_extra}",
            total(&fresh),
            total(&repaired)
        );
        // Mixed local trips, repeated destinations and long distinct trips.
        // Leave the same gate unloaded in both runs.
        for (i, t) in w.trips[3..].iter_mut().enumerate() {
            let west = t.a[0] < 1.;
            let (x, z) = match i % 3 {
                0 => (if west { 3 } else { WIDTH - 4 }, t.a[2] as usize),
                1 => (if west { WIDTH - 1 } else { 0 }, HEIGHT / 2),
                _ => continue,
            };
            t.b = [x as f32 + 0.5, 0., z as f32 + 0.5];
            t.end = w.grid[z][x];
        }
        let fair = run(&mut w, "mixed_fair", 1, Policy::Ordinary)?;
        let guide = run(&mut w, "mixed_guided_fair", 1, Policy::Guided)?;
        compare_costs(&w, "mixed_guided_fair", &fair, &guide)?;
        assert_eq!(
            run(&mut w, "mixed_guided_batched", QUANTUM, Policy::Guided)?,
            guide
        );
        Ok(())
    }
}

#[cfg(feature = "detour")]
fn main() -> Result<(), navmesh_rs::Error> {
    workload::compare()
}

#[cfg(not(feature = "detour"))]
fn main() {
    eprintln!("This example requires the detour feature.");
}
