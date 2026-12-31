#![cfg(feature = "detour")]

#[path = "../examples/district/mod.rs"]
mod district;
#[path = "common/island.rs"]
mod island;

use district::{cell, new_mesh, reload};
use navmesh_rs::detour::{
    DefaultFilter, GoalGuide, GoalGuideBuilder, NavMesh, NavMeshQuery, PathScheduler, PolyRef,
    SlotPolicy, Status,
};
use navmesh_rs::{Budget, Error, Limits, Progress};
use std::sync::Arc;

const START: [f32; 3] = [0.5, 0., 0.5];
const END: [f32; 3] = [5.5, 0., 0.5];

fn street() -> Result<(NavMesh, [PolyRef; 6]), Error> {
    let mut nav = new_mesh(16)?;
    let mut refs = [0; 6];
    for (x, r) in refs.iter_mut().enumerate() {
        *r = cell(&mut nav, x as i32, 0)?;
    }
    Ok((nav, refs))
}

fn one_at_a_time(nav: &NavMesh, mut builder: GoalGuideBuilder) -> Result<Arc<GoalGuide>, Error> {
    let reserved = builder.reserved_bytes();
    assert_eq!(
        builder.advance(nav, &mut Budget::new(0))?,
        Progress::Exhausted
    );
    for _ in 0..10_000 {
        let mut budget = Budget::new(1);
        let state = builder.advance(nav, &mut budget)?;
        assert_eq!(budget.used(), 1);
        assert_eq!(builder.reserved_bytes(), reserved);
        if state.is_done() {
            assert_eq!(builder.advance(nav, &mut Budget::new(0))?, Progress::Done);
            return Ok(Arc::new(builder.finish(nav)?));
        }
    }
    Err(Error::Failed)
}

#[test]
fn preparation_respects_capacity_and_rejects_stale_or_partial_tables() -> Result<(), Error> {
    let (mut nav, r) = street()?;
    let f = DefaultFilter::default();
    let start = |nav: &NavMesh, limit| GoalGuideBuilder::new(nav, r[5], &END, &f, limit);
    assert!(start(&nav, 10)?.finish(&nav).is_err());
    let mut small = start(&nav, 9)?;
    assert_eq!(
        small.advance(&nav, &mut Budget::unlimited()),
        Err(Error::LimitExceeded)
    );
    assert!(small.finish(&nav).is_err());
    let guide = one_at_a_time(&nav, start(&nav, 10)?)?;
    assert_eq!(guide.portals(), 10);
    assert!(matches!(
        GoalGuideBuilder::refresh(&nav, guide.clone(), &f, 9),
        Err(Error::LimitExceeded)
    ));
    assert!(matches!(
        GoalGuideBuilder::refresh(&nav.clone(), guide.clone(), &f, 10),
        Err(Error::MeshChanged)
    ));
    let mut finished = GoalGuideBuilder::refresh(&nav, guide, &f, 10)?;
    let mut shared = Budget::new(2048);
    assert!(finished.advance(&nav, &mut shared)?.is_done());
    let spent = shared.used();
    assert!(spent > 0 && shared.remaining() > 0);
    let mut other = start(&nav, 10)?;
    assert_eq!(
        other.advance(&nav.clone(), &mut shared),
        Err(Error::MeshChanged)
    );
    assert_eq!(shared.used(), spent);

    let mut partial = start(&nav, 10)?;
    assert_eq!(
        partial.advance(&nav, &mut Budget::new(23))?,
        Progress::Exhausted
    );
    nav.set_poly_area(r[2], 1)?;
    assert_eq!(partial.advance(&nav, &mut shared), Err(Error::MeshChanged));
    assert_eq!(shared.used(), spent);
    assert!(matches!(finished.finish(&nav), Err(Error::MeshChanged)));
    let mut stale = start(&nav, 10)?;
    reload(&mut nav, r[1])?;
    assert_eq!(stale.advance(&nav, &mut shared), Err(Error::MeshChanged));
    Ok(())
}

#[test]
fn sparse_builder_charges_allocated_slots_and_skips_empty_pages() -> Result<(), Error> {
    let max = 8192;
    let mut nav = NavMesh::with_policy(
        new_mesh(max)?.params(),
        Limits::UNLIMITED,
        SlotPolicy::Keyed {
            origin: [0, 0],
            width: max as u32,
            height: 1,
            max_layers: 1,
        },
    )?;
    let goal = cell(&mut nav, max - 1, 0)?;
    let f = DefaultFilter::default();
    let mut task = GoalGuideBuilder::new(&nav, goal, &[max as f32 - 0.5, 0., 0.5], &f, 0)?;
    let mut b = Budget::new(1);
    assert_eq!(task.advance(&nav, &mut b)?, Progress::Exhausted);
    b.reset(2048);
    assert!(task.advance(&nav, &mut b)?.is_done());
    assert!(b.used() >= 1024);
    assert_eq!(task.finish(&nav)?.portals(), 0);
    Ok(())
}

#[test]
fn refresh_reprices_unchanged_routes_and_finds_streamed_shortcuts() -> Result<(), Error> {
    let (mut nav, refs) = street()?;
    for x in 1..=3 {
        cell(&mut nav, x, 1)?;
    }
    let mut f = DefaultFilter::default();
    let mut queue = PathScheduler::new(&nav, 3, 16)?;
    let mut prior = one_at_a_time(&nav, GoalGuideBuilder::new(&nav, refs[5], &END, &f, 32)?)?;
    for revision in 1..=8 {
        match revision {
            1 => nav.set_poly_area(refs[2], 1)?,
            2 => f.area_cost[1] = 100.,
            3 => f.area_cost[1] = 0.25,
            4 => nav.set_poly_flags(refs[2], 0)?,
            5 => nav.set_poly_flags(refs[2], 1)?,
            6 => {
                nav.remove_tile(refs[2])?;
            }
            7 => {
                cell(&mut nav, 2, 0)?;
            }
            _ => reload(&mut nav, refs[4])?,
        }
        assert!(!prior.is_current(&nav, &f));
        let refreshed = Arc::new(prior.refresh(&nav, &f)?);
        let rebuilt = Arc::new(GoalGuide::new(&nav, refs[5], &END, &f)?);
        let sliced = one_at_a_time(&nav, GoalGuideBuilder::refresh(&nav, prior, &f, 32)?)?;
        assert_eq!(sliced.reused(), refreshed.reused());
        assert_eq!(sliced.expansions(), refreshed.expansions());
        assert_eq!(sliced.portals(), refreshed.portals());
        assert!(refreshed.is_current(&nav, &f));
        assert!(refreshed.reused() > 0);
        if revision == 8 {
            assert_eq!(refreshed.expansions(), 0);
        }
        let mut handles = Vec::new();
        for guide in [&refreshed, &rebuilt, &sliced] {
            handles.push(
                queue.submit_to_goal(&nav, refs[0], refs[5], &START, &END, &f, revision, guide)?,
            );
        }
        let s = queue.advance(&nav, &f, revision, &mut Budget::new(32));
        assert_eq!((s.goal_routes, s.turns, s.expansions), (3, s.emitted, 0));
        let p = queue.result(&nav, revision, &handles[0])?.unwrap();
        assert_eq!(p, queue.result(&nav, revision, &handles[1])?.unwrap());
        assert_eq!(p, queue.result(&nav, revision, &handles[2])?.unwrap());
        assert_eq!(
            p.path.len(),
            if matches!(revision, 2 | 4 | 6) { 8 } else { 6 }
        );
        let cost = NavMeshQuery::new(&nav, 8)?.corridor_cost(p.path, &START, &END, &f)?;
        match revision {
            3 | 5 => assert_eq!(cost, 4.25),
            2 | 4 | 6 => assert!(cost > 5. && cost < 7.),
            _ => assert_eq!(cost, 5.),
        }
        for h in handles {
            queue.remove(&h)?;
        }
        prior = sliced;
    }
    Ok(())
}

#[test]
fn committed_goal_routes_reject_edits_and_revisions_even_on_unrelated_tiles() -> Result<(), Error> {
    let (mut nav, refs) = street()?;
    let spare = cell(&mut nav, 9, 0)?;
    let f = DefaultFilter::default();
    let guide = Arc::new(GoalGuide::new(&nav, refs[5], &END, &f)?);
    let mut q = PathScheduler::new(&nav, 3, 6)?;
    let mut submit = || q.submit_to_goal(&nav, refs[0], refs[5], &START, &END, &f, 4, &guide);
    let (cancelled, ready, pending) = (submit()?, submit()?, submit()?);
    q.remove(&cancelled)?;
    assert_eq!(q.result(&nav, 4, &cancelled), Err(Error::InvalidRef));
    assert_eq!(q.advance(&nav, &f, 4, &mut Budget::new(0)).turns, 0);
    for _ in 0..11 {
        let s = q.advance(&nav, &f, 4, &mut Budget::new(1));
        assert_eq!((s.turns, s.emitted, s.expansions), (1, 1, 0));
    }
    assert_eq!(q.result(&nav, 4, &ready)?.unwrap().path, refs);
    assert_eq!(q.result(&nav, 5, &ready), Err(Error::MeshChanged));
    assert!(q.result(&nav, 4, &pending)?.is_none());
    reload(&mut nav, spare)?;
    assert_eq!(q.result(&nav, 4, &ready), Err(Error::MeshChanged));
    assert_eq!(q.advance(&nav, &f, 4, &mut Budget::new(1)).failed, 1);
    assert_eq!(q.result(&nav, 4, &pending), Err(Error::MeshChanged));
    let current = Arc::new(guide.refresh(&nav, &f)?);
    let h = q.submit_to_goal(&nav, refs[0], refs[5], &START, &END, &f, 4, &current)?;
    assert_eq!(q.advance(&nav, &f, 5, &mut Budget::new(1)).failed, 1);
    assert_eq!(q.result(&nav, 5, &h), Err(Error::MeshChanged));
    Ok(())
}

#[test]
fn mismatches_and_unavailable_routes_match_ordinary_sliced_diagnostics() -> Result<(), Error> {
    let (mut nav, refs) = street()?;
    let mut f = DefaultFilter::default();
    let guide = Arc::new(GoalGuide::new(&nav, refs[5], &END, &f)?);
    let compare =
        |nav: &NavMesh, f: &DefaultFilter, g: &Arc<GoalGuide>, end, nodes| -> Result<_, Error> {
            let mut q = PathScheduler::new(nav, 2, nodes)?;
            let h = q.submit_to_goal(nav, refs[0], refs[5], &START, &end, f, 0, g)?;
            let ordinary = q.submit(nav, refs[0], refs[5], &START, &end, f, 0)?;
            let s = q.advance(nav, f, 0, &mut Budget::new(64));
            assert_eq!((s.goal_routes, s.completed), (0, 2));
            let p = q.result(nav, 0, &h)?.unwrap();
            assert_eq!(p, q.result(nav, 0, &ordinary)?.unwrap());
            Ok(p.status)
        };
    assert_eq!(compare(&nav.clone(), &f, &guide, END, 8)?, Status::OK);
    assert!(matches!(
        guide.refresh(&nav.clone(), &f),
        Err(Error::MeshChanged)
    ));
    assert_eq!(compare(&nav, &f, &guide, [5.2, 0., 0.5], 8)?, Status::OK);
    assert!(compare(&nav, &f, &guide, END, 5)?.has_detail(Status::OUT_OF_NODES));
    f.area_cost[2] = 0.5;
    assert_eq!(compare(&nav, &f, &guide, END, 8)?, Status::OK);
    f.area_cost[2] = 1.;
    nav.unload_tile(refs[2])?;
    let stale = compare(&nav, &f, &guide, END, 8)?;
    assert!(stale.has_detail(Status::PARTIAL_RESULT));
    assert!(stale.has_detail(Status::UNLOADED_BORDER));
    let refreshed = Arc::new(guide.refresh(&nav, &f)?);
    assert_eq!(compare(&nav, &f, &refreshed, END, 8)?, stale);
    Ok(())
}

#[test]
fn disallowed_endpoints_and_nonpositive_or_nonfinite_prices_fail_before_admission()
-> Result<(), Error> {
    let (mut nav, refs) = street()?;
    let mut f = DefaultFilter::default();
    let guide = Arc::new(GoalGuide::new(&nav, refs[5], &END, &f)?);
    let mut q = PathScheduler::new(&nav, 1, 8)?;
    for invalid in [0., -1., f32::NAN, f32::INFINITY] {
        f.area_cost[2] = invalid;
        assert!(GoalGuide::new(&nav, refs[5], &END, &f).is_err());
        assert!(
            q.submit_to_goal(&nav, refs[0], refs[5], &START, &END, &f, 0, &guide)
                .is_err()
        );
    }
    f.area_cost[2] = 1.;
    nav.set_poly_flags(refs[0], 0)?;
    assert_eq!(
        q.submit_to_goal(&nav, refs[0], refs[5], &START, &END, &f, 0, &guide),
        Err(Error::InvalidRef)
    );
    nav.set_poly_flags(refs[5], 0)?;
    assert!(matches!(guide.refresh(&nav, &f), Err(Error::InvalidRef)));
    assert_eq!(q.pending(), 0);
    Ok(())
}

#[test]
fn reverse_labels_respect_baked_one_way_off_mesh_links() -> Result<(), Error> {
    let (mut nav, mut refs) = street()?;
    nav.remove_tile(refs[0])?;
    refs[0] = island::add_island(&mut nav)?;
    let f = DefaultFilter::default();
    let mut q = PathScheduler::new(&nav, 2, 8)?;
    let outward = one_at_a_time(&nav, GoalGuideBuilder::new(&nav, refs[5], &END, &f, 32)?)?;
    let inward = Arc::new(GoalGuide::new(&nav, refs[0], &START, &f)?);
    let ok = q.submit_to_goal(&nav, refs[0], refs[5], &START, &END, &f, 0, &outward)?;
    let blocked = q.submit_to_goal(&nav, refs[5], refs[0], &END, &START, &f, 0, &inward)?;
    let s = q.advance(&nav, &f, 0, &mut Budget::new(64));
    assert_eq!(s.goal_routes, 1);
    assert_eq!(q.result(&nav, 0, &ok)?.unwrap().path[1], refs[0] | 1);
    assert!(
        q.result(&nav, 0, &blocked)?
            .unwrap()
            .status
            .has_detail(Status::PARTIAL_RESULT)
    );
    Ok(())
}

#[test]
fn every_grid_entrance_matches_exhaustive_corridor_cost_under_area_and_pass_edits()
-> Result<(), Error> {
    let mut nav = new_mesh(16)?;
    let mut refs = [0; 9];
    for (i, r) in refs.iter_mut().enumerate() {
        *r = cell(&mut nav, (i % 3) as i32, (i / 3) as i32)?;
        nav.set_poly_area(*r, i as u8)?;
    }
    nav.set_poly_flags(refs[4], 3)?;
    let goal = [2.4, 0., 2.9];
    let mut filter = DefaultFilter::default();
    let mut guide = GoalGuide::new(&nav, refs[8], &goal, &filter)?;
    let mut jobs = PathScheduler::new(&nav, 1, 32)?;
    let q = NavMeshQuery::new(&nav, 8)?;
    for (revision, center, excluded) in [(0, 4., 0), (1, 0.125, 0), (2, 0.125, 2), (3, 0.125, 0)] {
        filter.area_cost[..9].copy_from_slice(&[1., 1.5, 2., 1., center, 1., 1.25, 2., 3.]);
        filter.exclude_flags = excluded;
        let g = Arc::new(guide.refresh(&nav, &filter)?);
        for (i, &start) in refs[..8].iter().enumerate() {
            if i == 4 && excluded != 0 {
                continue;
            }
            let from = [(i % 3) as f32 + 0.2, 0., (i / 3) as f32 + 0.9];
            // Independent enumeration of every simple corridor on this 3x3
            // grid. No guide labels or search heuristic enter the reference.
            let mut frontier = vec![vec![start]];
            let mut minimum = f32::INFINITY;
            while let Some(path) = frontier.pop() {
                let at = *path.last().unwrap();
                if at == refs[8] {
                    minimum = minimum.min(q.corridor_cost(&path, &from, &goal, &filter)?);
                    continue;
                }
                for &next in &refs {
                    if (next == refs[4] && excluded != 0)
                        || path.contains(&next)
                        || q.portal_points(at, next).is_err()
                    {
                        continue;
                    }
                    let mut longer = path.clone();
                    longer.push(next);
                    frontier.push(longer);
                }
            }
            let h =
                jobs.submit_to_goal(&nav, start, refs[8], &from, &goal, &filter, revision, &g)?;
            let s = jobs.advance(&nav, &filter, revision, &mut Budget::new(32));
            assert_eq!(s.goal_routes, 1);
            let actual = jobs.result(&nav, revision, &h)?.unwrap();
            let cost = q.corridor_cost(actual.path, &from, &goal, &filter)?;
            assert!((cost - minimum).abs() <= 0.00001);
            jobs.remove(&h)?;
        }
        guide = Arc::into_inner(g).unwrap();
    }
    Ok(())
}

#[test]
fn refresh_keeps_emission_length_when_a_large_price_masks_a_cheaper_detour() -> Result<(), Error> {
    let (mut nav, r) = street()?;
    // The approach through cell 1 costs much more than either suffix.
    // 0--1--2--3--4--5
    //       |  |  |
    //       a--b--c
    let [a, b, c] = [
        cell(&mut nav, 2, 1)?,
        cell(&mut nav, 3, 1)?,
        cell(&mut nav, 4, 1)?,
    ];
    nav.set_poly_area(r[1], 1)?;
    nav.set_poly_area(r[3], 2)?;
    for v in [a, b, c] {
        nav.set_poly_area(v, 3)?;
    }
    let mut filter = DefaultFilter::default();
    filter.area_cost[1] = 2f32.powi(80);
    filter.area_cost[2] = 4.;
    filter.area_cost[3] = 20.;
    let old = Arc::new(GoalGuide::new(&nav, r[5], &END, &filter)?);
    let mut jobs = PathScheduler::new(&nav, 1, 8)?;
    let mut route = |guide: &Arc<GoalGuide>, f: &DefaultFilter, revision| -> Result<_, Error> {
        let handle = jobs.submit_to_goal(&nav, r[0], r[5], &START, &END, f, revision, guide)?;
        let frame = jobs.advance(&nav, f, revision, &mut Budget::new(8));
        let path = jobs.result(&nav, revision, &handle)?.unwrap().path.to_vec();
        assert_eq!(
            (frame.goal_routes, frame.turns, frame.expansions),
            (1, path.len() as u64, 0)
        );
        jobs.remove(&handle)?;
        Ok(path)
    };
    assert_eq!(route(&old, &filter, 0)?, r);
    // The successor at 2 gets a cheaper but longer path. Its improvement
    // rounds away when added to cell 1's price, even in f64.
    filter.area_cost[3] = 0.1;
    let fresh = Arc::new(GoalGuide::new(&nav, r[5], &END, &filter)?);
    let expected = route(&fresh, &filter, 1)?;
    assert_eq!(expected, [r[0], r[1], r[2], a, b, c, r[4], r[5]]);
    let refreshed = Arc::new(old.refresh(&nav, &filter)?);
    assert_eq!(route(&refreshed, &filter, 1)?, expected);
    let sliced = one_at_a_time(&nav, GoalGuideBuilder::refresh(&nav, old, &filter, 32)?)?;
    assert_eq!(route(&sliced, &filter, 1)?, expected);
    assert_eq!(sliced.reused(), 0);
    assert_eq!(sliced.expansions(), refreshed.expansions());

    // One slot short must select the documented A* fallback at admission.
    let mut small = PathScheduler::new(&nav, 2, 7)?;
    let guided = small.submit_to_goal(&nav, r[0], r[5], &START, &END, &filter, 1, &refreshed)?;
    let ordinary = small.submit(&nav, r[0], r[5], &START, &END, &filter, 1)?;
    let frame = small.advance(&nav, &filter, 1, &mut Budget::new(64));
    assert_eq!(
        (frame.goal_routes, frame.completed, frame.failed),
        (0, 2, 0)
    );
    assert_eq!(
        small.result(&nav, 1, &guided)?,
        small.result(&nav, 1, &ordinary)?
    );
    Ok(())
}
