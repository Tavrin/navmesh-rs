#![cfg(feature = "detour")]

#[path = "../examples/district/mod.rs"]
mod district;
#[path = "common/island.rs"]
mod island;

use district::{cell, new_mesh, reload};
use navmesh_rs::detour::{
    DefaultFilter, NavMesh, NavMeshQuery, PathHandle, PathScheduler, PolyRef, Status,
};
use navmesh_rs::{Budget, Error};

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

fn submit(q: &mut PathScheduler, nav: &NavMesh, refs: &[PolyRef; 6]) -> Result<PathHandle, Error> {
    q.submit(
        nav,
        refs[0],
        refs[5],
        &START,
        &END,
        &DefaultFilter::default(),
        0,
    )
}

#[test]
fn round_robin_survives_cancellation_capacity_and_recycled_handles() -> Result<(), Error> {
    let (nav, refs) = street()?;
    let filter = DefaultFilter::default();
    let mut queue = PathScheduler::new(&nav, 3, 8)?;
    let mut other = PathScheduler::new(&nav, 3, 8)?;
    let first = submit(&mut queue, &nav, &refs)?;
    let second = queue.submit(&nav, refs[0], refs[0], &START, &START, &filter, 0)?;
    let third = submit(&mut queue, &nav, &refs)?;
    assert_eq!(submit(&mut queue, &nav, &refs), Err(Error::LimitExceeded));
    let foreign = submit(&mut other, &nav, &refs)?;
    assert_ne!(first, foreign);
    assert_eq!(queue.remove(&foreign), Err(Error::InvalidRef));
    let mut frame = Budget::new(0);
    assert_eq!(queue.advance(&nav, &filter, 0, &mut frame).turns, 0);
    assert!(frame.is_exhausted());
    frame.reset(1);
    assert_eq!(queue.advance(&nav, &filter, 0, &mut frame).expansions, 1);
    assert_eq!(queue.advance(&nav, &filter, 0, &mut frame).turns, 0);
    assert_eq!(queue.ready(), 0);
    frame.reset(1);
    assert_eq!(queue.advance(&nav, &filter, 0, &mut frame).emitted, 1);
    assert_eq!(queue.next_ready(), Some(second.clone()));
    assert_eq!(queue.result(&nav, 0, &second)?.unwrap().path, &refs[..1]);
    assert!(queue.result(&nav, 0, &first)?.is_none());
    queue.remove(&third)?;
    let replacement = submit(&mut queue, &nav, &refs)?;
    assert_ne!(third, replacement);
    assert_eq!(queue.remove(&third), Err(Error::InvalidRef));
    assert_eq!(queue.result(&nav, 0, &third), Err(Error::InvalidRef));
    assert_eq!(queue.pending(), 2);
    let mut rest = Budget::new(50);
    let stats = queue.advance(&nav, &filter, 0, &mut rest);
    assert_eq!((stats.turns, stats.expansions, stats.emitted), (23, 11, 12));
    assert_eq!(rest.used(), 23);
    assert_eq!((queue.pending(), queue.ready()), (0, 3));
    // Removing a completed middle entry preserves the order of the rest.
    queue.remove(&first)?;
    assert_eq!(queue.next_ready(), Some(second.clone()));
    queue.remove(&second)?;
    assert_eq!(queue.next_ready(), Some(replacement.clone()));
    assert_eq!(queue.result(&nav, 0, &replacement)?.unwrap().path, refs);
    queue.remove(&replacement)?;
    assert_eq!(queue.next_ready(), None);
    Ok(())
}

#[test]
fn every_emitted_parent_costs_one_turn_and_ready_paths_are_revalidated() -> Result<(), Error> {
    let (mut nav, refs) = street()?;
    let mut scheduler = PathScheduler::new(&nav, 1, 8)?;
    let f = DefaultFilter::default();
    let handle = submit(&mut scheduler, &nav, &refs)?;
    let stats = scheduler.advance(&nav, &f, 0, &mut Budget::new(6));
    assert_eq!((stats.expansions, stats.emitted), (6, 0));
    let unrelated = cell(&mut nav, 12, 4)?;
    for i in 0..6 {
        reload(&mut nav, unrelated)?;
        let stats = scheduler.advance(&nav, &f, 0, &mut Budget::new(1));
        assert_eq!((stats.turns, stats.expansions, stats.emitted), (1, 0, 1));
        assert_eq!(scheduler.result(&nav, 0, &handle)?.is_some(), i == 5);
    }
    nav.remove_tile(unrelated)?;
    let output = scheduler.result(&nav, 0, &handle)?.unwrap();
    assert_eq!(output.path, refs);
    assert_eq!(output.status, Status::OK);
    assert_eq!(scheduler.result(&nav, 1, &handle), Err(Error::MeshChanged));
    assert_eq!(
        scheduler.result(&nav.clone(), 0, &handle),
        Err(Error::MeshChanged)
    );
    reload(&mut nav, refs[3])?;
    assert_eq!(scheduler.result(&nav, 0, &handle), Err(Error::MeshChanged));
    Ok(())
}

#[test]
fn stale_jobs_never_drain_the_queue_in_one_turn() -> Result<(), Error> {
    let (mut nav, refs) = street()?;
    let mut queue = PathScheduler::new(&nav, 4, 8)?;
    let f = DefaultFilter::default();
    let jobs = (0..4)
        .map(|_| submit(&mut queue, &nav, &refs))
        .collect::<Result<Vec<_>, _>>()?;
    assert_eq!(
        queue.advance(&nav, &f, 0, &mut Budget::new(4)).expansions,
        4
    );
    // The second tile is queued but has not yet been expanded.
    reload(&mut nav, refs[1])?;
    for (i, job) in jobs.iter().enumerate() {
        let stats = queue.advance(&nav, &f, 0, &mut Budget::new(1));
        assert_eq!((stats.turns, stats.failed, stats.expansions), (1, 1, 0));
        assert_eq!(queue.pending(), 3 - i);
        assert_eq!(queue.next_ready().as_ref(), Some(job));
        assert_eq!(queue.result(&nav, 0, job), Err(Error::MeshChanged));
        queue.remove(job)?;
    }
    let job = submit(&mut queue, &nav, &refs)?;
    assert_eq!(queue.advance(&nav, &f, 5, &mut Budget::new(1)).failed, 1);
    assert_eq!(queue.result(&nav, 0, &job), Err(Error::MeshChanged));
    Ok(())
}

#[test]
fn partial_paths_match_sliced_search_with_bounded_border_diagnostics() -> Result<(), Error> {
    for nodes in [2, 8] {
        let (mut nav, refs) = street()?;
        nav.unload_tile(refs[3])?;
        let filter = DefaultFilter::default();
        let mut oracle = NavMeshQuery::new(&nav, nodes)?;
        oracle.init_sliced_find_path(refs[0], refs[5], &START, &END, &filter, 0)?;
        oracle.update_sliced_find_path(16, &filter)?;
        let mut path = Vec::new();
        let expected = oracle.finalize_sliced_find_path(&filter, &mut path, nodes + 1)?;
        assert!(expected.has_detail(Status::PARTIAL_RESULT));
        assert_eq!(expected.has_detail(Status::OUT_OF_NODES), nodes == 2);
        assert_eq!(expected.has_detail(Status::UNLOADED_BORDER), nodes == 8);
        let mut queue = PathScheduler::new(&nav, 1, nodes)?;
        let job = submit(&mut queue, &nav, &refs)?;
        let mut checks = 0;
        for _ in 0..12 {
            if queue.pending() == 0 {
                break;
            }
            let stats = queue.advance(&nav, &filter, 0, &mut Budget::new(1));
            assert_eq!(stats.expansions + stats.emitted + stats.border_checks, 1);
            checks += stats.border_checks;
        }
        let result = queue.result(&nav, 0, &job)?.unwrap();
        assert_eq!(result.path, path);
        assert_eq!(result.status, expected);
        assert_eq!(checks, nodes.min(3) as u64);
        cell(&mut nav, 14, 0)?;
        assert_eq!(queue.result(&nav, 0, &job), Err(Error::MeshChanged));
    }
    Ok(())
}

#[test]
fn off_mesh_frontier_rejects_an_unrelated_arrival_before_expanding() -> Result<(), Error> {
    let (mut nav, mut refs) = street()?;
    nav.remove_tile(refs[0])?;
    refs[0] = island::add_island(&mut nav)?;
    let link = refs[0] | 1;
    assert!(nav.off_mesh_connection_by_ref(link).is_some());
    let filter = DefaultFilter::default();
    // Verify that the island really reaches the opposite bank, so this
    // exercises the link rather than the partial-path invalidation rule.
    let mut oracle = NavMeshQuery::new(&nav, 8)?;
    oracle.init_sliced_find_path(refs[0], refs[5], &START, &END, &filter, 0)?;
    assert!(
        oracle
            .update_sliced_find_path(1, &filter)?
            .0
            .is_in_progress()
    );
    assert_eq!(oracle.update_sliced_find_path(8, &filter)?.0, Status::OK);
    assert!(oracle.is_in_closed_list(link));
    assert!(oracle.is_in_closed_list(refs[5]));

    let mut queue = PathScheduler::new(&nav, 1, 8)?;
    let job = submit(&mut queue, &nav, &refs)?;
    // Both endpoints are ground. Only the freshly discovered frontier
    // contains the baked link. It has not yet been expanded.
    let first = queue.advance(&nav, &filter, 0, &mut Budget::new(1));
    assert_eq!((first.expansions, queue.pending()), (1, 1));
    let unrelated = cell(&mut nav, 14, 0)?;
    let next = queue.advance(&nav, &filter, 0, &mut Budget::new(1));
    assert_eq!((next.turns, next.failed, next.expansions), (1, 1, 0));
    assert_eq!(queue.result(&nav, 0, &job), Err(Error::MeshChanged));

    // Reusing the slot for a ground-only path clears the off-mesh history.
    queue.remove(&job)?;
    let job = queue.submit(&nav, refs[1], refs[5], &[1.5, 0., 0.5], &END, &filter, 0)?;
    let first = queue.advance(&nav, &filter, 0, &mut Budget::new(1));
    assert_eq!(first.expansions, 1);
    nav.remove_tile(unrelated)?;
    let rest = queue.advance(&nav, &filter, 0, &mut Budget::new(16));
    assert_eq!(rest.completed, 1);
    assert_eq!(queue.result(&nav, 0, &job)?.unwrap().path, &refs[1..]);
    Ok(())
}

#[test]
fn partial_path_rejects_an_edit_before_the_first_border_check() -> Result<(), Error> {
    let (mut nav, refs) = street()?;
    nav.unload_tile(refs[3])?;
    let filter = DefaultFilter::default();
    let mut queue = PathScheduler::new(&nav, 1, 8)?;
    let job = submit(&mut queue, &nav, &refs)?;
    // The three reachable squares exhaust the frontier on the last turn.
    let search = queue.advance(&nav, &filter, 0, &mut Budget::new(3));
    assert_eq!(
        (search.expansions, search.border_checks, queue.pending()),
        (3, 0, 1)
    );
    cell(&mut nav, 14, 0)?;
    let next = queue.advance(&nav, &filter, 0, &mut Budget::new(1));
    assert_eq!((next.turns, next.failed), (1, 1));
    assert_eq!(
        (next.expansions, next.border_checks, next.emitted),
        (0, 0, 0)
    );
    assert_eq!(queue.result(&nav, 0, &job), Err(Error::MeshChanged));
    Ok(())
}

#[test]
fn longer_turns_survive_frame_boundaries_and_cancel_without_stealing_credit() -> Result<(), Error> {
    let (nav, refs) = street()?;
    let filter = DefaultFilter::default();
    let mut q = PathScheduler::new(&nav, 3, 8)?;
    assert!(matches!(q.set_quantum(0), Err(Error::InvalidParameter(_))));
    q.set_quantum(12)?;
    let a = submit(&mut q, &nav, &refs)?;
    let b = submit(&mut q, &nav, &refs)?;
    let c = submit(&mut q, &nav, &refs)?;
    assert_eq!(q.advance(&nav, &filter, 0, &mut Budget::new(5)).turns, 5);
    q.remove(&a)?;
    for _ in 0..11 {
        assert_eq!(
            q.advance(&nav, &filter, 0, &mut Budget::new(1)).completed,
            0
        );
    }
    assert_eq!(
        q.advance(&nav, &filter, 0, &mut Budget::new(1)).completed,
        1
    );
    assert_eq!(q.result(&nav, 0, &b)?.unwrap().path, refs);
    assert_eq!(q.result(&nav, 0, &c)?, None);
    q.remove(&b)?;
    // A short job behind an unfinished one gets a turn after the quantum.
    let quick = q.submit(&nav, refs[0], refs[0], &START, &START, &filter, 0)?;
    q.set_quantum(3)?;
    assert_eq!(
        q.advance(&nav, &filter, 0, &mut Budget::new(3)).expansions,
        3
    );
    assert_eq!(
        q.advance(&nav, &filter, 0, &mut Budget::new(1)).completed,
        1
    );
    assert_eq!(q.next_ready(), Some(quick));
    assert_eq!(q.advance(&nav, &filter, 0, &mut Budget::new(20)).turns, 9);
    assert_eq!(q.result(&nav, 0, &c)?.unwrap().path, refs);
    Ok(())
}

fn repair(q: &mut PathScheduler, nav: &NavMesh, refs: &[PolyRef; 6]) -> Result<PathHandle, Error> {
    q.submit_repair(
        nav,
        refs[0],
        refs[5],
        &START,
        &END,
        &DefaultFilter::default(),
        0,
        refs,
    )
}

#[test]
fn intact_hint_checks_each_polygon_and_rejects_stale_reads() -> Result<(), Error> {
    let (mut nav, refs) = street()?;
    let f = DefaultFilter::default();
    let mut q = PathScheduler::new(&nav, 1, 8)?;
    let spare = cell(&mut nav, 11, 7)?;
    let h = repair(&mut q, &nav, &refs)?;
    for i in 0..6 {
        reload(&mut nav, spare)?;
        let stats = q.advance(&nav, &f, 0, &mut Budget::new(1));
        assert_eq!(
            (
                stats.turns,
                stats.hint_checks,
                stats.expansions,
                stats.emitted
            ),
            (1, 1, 0, 0)
        );
        assert_eq!(stats.revalidated, usize::from(i == 5));
        assert_eq!(q.result(&nav, 0, &h)?.is_some(), i == 5);
    }
    let p = q.result(&nav, 0, &h)?.unwrap();
    assert_eq!((p.status, p.path), (Status::OK, &refs[..]));
    assert_eq!(q.result(&nav, 1, &h), Err(Error::MeshChanged));
    reload(&mut nav, refs[2])?;
    assert_eq!(q.result(&nav, 0, &h), Err(Error::MeshChanged));
    q.remove(&h)?;
    let h = repair(&mut q, &nav, &refs)?;
    assert_eq!(q.advance(&nav, &f, 0, &mut Budget::new(3)).hint_checks, 3);
    reload(&mut nav, refs[2])?;
    let s = q.advance(&nav, &f, 0, &mut Budget::new(1));
    assert_eq!((s.hint_checks, s.failed), (0, 1));
    assert_eq!(q.result(&nav, 0, &h), Err(Error::MeshChanged));
    Ok(())
}

#[test]
fn ground_repair_matches_the_detour_and_protects_retained_tiles() -> Result<(), Error> {
    let (mut nav, refs) = street()?;
    let [a, b, c] = [
        cell(&mut nav, 1, 1)?,
        cell(&mut nav, 2, 1)?,
        cell(&mut nav, 3, 1)?,
    ];
    let spare = cell(&mut nav, 14, 7)?;
    nav.set_poly_flags(refs[2], 0)?;
    let mut q = PathScheduler::new(&nav, 2, 16)?;
    let h = repair(&mut q, &nav, &refs)?;
    let f = DefaultFilter::default();
    let mut repaired = 0;
    for _ in 0..50 {
        if q.pending() == 0 {
            break;
        }
        reload(&mut nav, spare)?;
        let s = q.advance(&nav, &f, 0, &mut Budget::new(1));
        assert_eq!((s.turns, s.fallbacks, s.failed), (1, 0, 0));
        assert_eq!(s.expansions + s.hint_checks + s.emitted + s.repair_steps, 1);
        repaired += s.repaired;
    }
    assert_eq!(repaired, 1);
    let full = submit(&mut q, &nav, &refs)?;
    q.advance(&nav, &f, 0, &mut Budget::new(40));
    let p = q.result(&nav, 0, &h)?.unwrap();
    assert_eq!(
        p.path,
        [refs[0], refs[1], a, b, c, refs[3], refs[4], refs[5]]
    );
    assert_eq!(p.status, Status::OK);
    assert_eq!(p, q.result(&nav, 0, &full)?.unwrap());
    // The bridge search ended at refs[3]. The output still depends on refs[4].
    reload(&mut nav, refs[4])?;
    assert_eq!(q.result(&nav, 0, &h), Err(Error::MeshChanged));
    Ok(())
}

#[test]
fn missing_middle_and_long_failed_search_retry_with_original_partial_diagnostics()
-> Result<(), Error> {
    let mut nav = new_mesh(128)?;
    let mut refs = [0; 6];
    for (x, r) in refs.iter_mut().enumerate() {
        *r = cell(&mut nav, x as i32, 0)?;
    }
    for z in 1..=70 {
        cell(&mut nav, 2, z)?;
    }
    nav.unload_tile(refs[3])?;
    let mut q = PathScheduler::new(&nav, 2, 100)?;
    let h = repair(&mut q, &nav, &refs)?;
    let full = submit(&mut q, &nav, &refs)?;
    let s = q.advance(&nav, &DefaultFilter::default(), 0, &mut Budget::new(1000));
    assert_eq!((s.completed, s.failed, s.fallbacks), (2, 0, 1));
    // One bridge setup and three turns to retire more than 64 nodes.
    assert_eq!(s.repair_steps, 4);
    assert_eq!(
        s.turns,
        s.repair_steps + s.hint_checks + s.expansions + s.border_checks + s.emitted
    );
    let p = q.result(&nav, 0, &h)?.unwrap();
    assert!(p.status.has_detail(Status::PARTIAL_RESULT));
    assert!(p.status.has_detail(Status::UNLOADED_BORDER));
    assert_eq!(p, q.result(&nav, 0, &full)?.unwrap());
    Ok(())
}

#[test]
fn malformed_hints_and_blocked_endpoints_cannot_return_success() -> Result<(), Error> {
    let (mut nav, refs) = street()?;
    let f = DefaultFilter::default();
    let mut q = PathScheduler::new(&nav, 1, 6)?;
    for bad in [
        &refs[..5],
        &refs[1..],
        &[refs[0], refs[1], refs[1], refs[5]],
    ] {
        assert!(matches!(
            q.submit_repair(&nav, refs[0], refs[5], &START, &END, &f, 0, bad),
            Err(Error::InvalidParameter(_))
        ));
    }
    assert_eq!(
        q.submit_repair(
            &nav,
            refs[0],
            refs[5],
            &START,
            &END,
            &f,
            0,
            &[refs[0], 1, 2, 3, 4, 5, refs[5]]
        ),
        Err(Error::LimitExceeded)
    );
    nav.set_poly_flags(refs[5], 0)?;
    let h = repair(&mut q, &nav, &refs)?;
    let s = q.advance(&nav, &f, 0, &mut Budget::new(6));
    assert_eq!((s.turns, s.hint_checks, s.failed), (6, 5, 1));
    assert_eq!(q.result(&nav, 0, &h), Err(Error::InvalidRef));
    Ok(())
}

#[test]
fn valid_polygons_without_a_forward_portal_still_need_search() -> Result<(), Error> {
    let (nav, refs) = street()?;
    let f = DefaultFilter::default();
    let mut q = PathScheduler::new(&nav, 1, 8)?;
    let hint = [refs[0], refs[1], refs[4], refs[5]];
    let h = q.submit_repair(&nav, refs[0], refs[5], &START, &END, &f, 0, &hint)?;
    let s = q.advance(&nav, &f, 0, &mut Budget::new(30));
    assert_eq!((s.hint_checks, s.revalidated, s.repaired), (4, 0, 1));
    assert_eq!(q.result(&nav, 0, &h)?.unwrap().path, refs);
    Ok(())
}

#[test]
fn bridge_that_doubles_back_onto_a_retained_prefix_retries_without_a_loop() -> Result<(), Error> {
    let (mut nav, refs) = street()?;
    nav.set_poly_flags(refs[2], 0)?;
    // Reaching the bypass from refs[1] requires walking back across refs[0].
    for x in 0..=3 {
        cell(&mut nav, x, 2)?;
    }
    let bypass = cell(&mut nav, 0, 1)?;
    cell(&mut nav, 3, 1)?;
    let mut q = PathScheduler::new(&nav, 2, 16)?;
    let h = repair(&mut q, &nav, &refs)?;
    let full = submit(&mut q, &nav, &refs)?;
    let s = q.advance(&nav, &DefaultFilter::default(), 0, &mut Budget::new(100));
    assert_eq!((s.fallbacks, s.repaired, s.completed), (1, 0, 2));
    assert_eq!(
        s.turns,
        s.repair_steps + s.hint_checks + s.expansions + s.emitted
    );
    let p = q.result(&nav, 0, &h)?.unwrap();
    assert_eq!(p.status, Status::OK);
    assert_eq!(p.path[1], bypass);
    assert_eq!(p, q.result(&nav, 0, &full)?.unwrap());
    Ok(())
}

#[test]
fn off_mesh_hints_and_bridges_always_take_the_full_search() -> Result<(), Error> {
    let (mut nav, mut refs) = street()?;
    nav.remove_tile(refs[0])?;
    refs[0] = island::add_island(&mut nav)?;
    let link = refs[0] | 1;
    let expected = [refs[0], link, refs[1], refs[2], refs[3], refs[4], refs[5]];
    let f = DefaultFilter::default();
    let mut q = PathScheduler::new(&nav, 2, 16)?;
    let hint = q.submit_repair(&nav, refs[0], refs[5], &START, &END, &f, 0, &expected)?;
    let bridge = repair(&mut q, &nav, &refs)?;
    let s = q.advance(&nav, &f, 0, &mut Budget::new(100));
    assert_eq!(
        (s.fallbacks, s.revalidated, s.repaired, s.completed),
        (2, 0, 0, 2)
    );
    for h in [hint, bridge] {
        let p = q.result(&nav, 0, &h)?.unwrap();
        assert_eq!(p.path, expected);
        assert_eq!(p.status, Status::OK);
    }
    Ok(())
}

#[test]
fn owned_hint_preparation_obeys_turns_cancellation_and_stale_checks() -> Result<(), Error> {
    let (mut nav, refs) = street()?;
    let f = DefaultFilter::default();
    let mut q = PathScheduler::new(&nav, 1, 16)?;
    assert!(q.reserve_owned_repairs(17).is_err());
    q.reserve_owned_repairs(refs.len())?;
    let base = q.reserved_bytes();
    let submit_hint = |q: &mut PathScheduler, n: &NavMesh, hint| {
        q.submit_repair_owned(n, refs[0], refs[5], &START, &END, &f, 0, hint)
    };
    let h = submit_hint(&mut q, &nav, refs.to_vec())?;
    assert!(q.reserve_owned_repairs(refs.len()).is_err());
    assert_eq!(q.advance(&nav, &f, 0, &mut Budget::new(0)).turns, 0);
    for _ in 0..2 {
        let s = q.advance(&nav, &f, 0, &mut Budget::new(1));
        assert_eq!((s.preparation_steps, s.hint_checks, s.completed), (1, 0, 0));
    }
    let stats = q.advance(&nav, &f, 0, &mut Budget::new(6));
    assert_eq!((stats.revalidated, stats.hint_checks), (1, 6));
    assert_eq!(q.result(&nav, 0, &h)?.unwrap().path, refs);
    assert_eq!(q.expansions(&h)?, 0);
    q.remove(&h)?;
    assert_eq!(q.expansions(&h), Err(Error::InvalidRef));
    assert_eq!(q.reserved_bytes(), base);
    let cancel = submit_hint(&mut q, &nav, refs.to_vec())?;
    q.advance(&nav, &f, 0, &mut Budget::new(1));
    q.remove(&cancel)?;
    assert_eq!(q.reserved_bytes(), base);
    let stale = submit_hint(&mut q, &nav, refs.to_vec())?;
    q.advance(&nav, &f, 0, &mut Budget::new(1));
    reload(&mut nav, refs[5])?;
    assert_eq!(q.advance(&nav, &f, 0, &mut Budget::new(1)).failed, 1);
    assert_eq!(q.result(&nav, 0, &stale), Err(Error::MeshChanged));
    q.remove(&stale)?;
    let bad = submit_hint(&mut q, &nav, vec![refs[0], refs[1], refs[1], refs[5]])?;
    let s = q.advance(&nav, &f, 0, &mut Budget::new(1));
    assert_eq!((s.failed, s.turns, s.hint_checks), (1, 1, 0));
    assert!(matches!(
        q.result(&nav, 0, &bad),
        Err(Error::InvalidParameter(_))
    ));
    q.remove(&bad)?;
    let bridge = submit_hint(&mut q, &nav, vec![refs[0], refs[1], refs[4], refs[5]])?;
    let s = q.advance(&nav, &f, 0, &mut Budget::new(30));
    assert_eq!((s.preparation_steps, s.repaired), (1, 1));
    assert_eq!(q.result(&nav, 0, &bridge)?.unwrap().path, refs);
    Ok(())
}

#[test]
fn guided_jobs_check_revisions_and_reject_foreign_stale_or_nonuniform_hints() -> Result<(), Error> {
    use navmesh_rs::detour::RouteGuide;
    use std::sync::Arc;
    let (mut nav, refs) = street()?;
    let spare = cell(&mut nav, 11, 7)?;
    assert!(RouteGuide::new(&nav, &[], 1.).is_err());
    assert!(RouteGuide::new(&nav, &[refs[1]; 2], 1.).is_err());
    assert!(RouteGuide::new(&nav, &[refs[2]], f32::NAN).is_err());
    let guide = Arc::new(RouteGuide::new(&nav, &[refs[0], refs[5]], 1.)?);
    assert!(guide.is_current(&nav));
    assert_eq!(guide.tile_visits(), 12);
    let mut f = DefaultFilter::default();
    let mut q = PathScheduler::new(&nav, 1, 8)?;
    let start = |q: &mut PathScheduler, n: &NavMesh, f: &DefaultFilter| {
        q.submit_guided(n, refs[0], refs[5], &START, &END, f, 0, &guide)
    };
    let other = nav.clone();
    assert!(!guide.is_current(&other));
    let foreign = start(&mut q, &other, &f)?;
    assert_eq!(
        q.advance(&other, &f, 0, &mut Budget::new(20))
            .guided_expansions,
        0
    );
    q.remove(&foreign)?;
    f.area_cost[1] = 2.;
    let unequal = start(&mut q, &nav, &f)?;
    assert_eq!(
        q.advance(&nav, &f, 0, &mut Budget::new(20))
            .guided_expansions,
        0
    );
    q.remove(&unequal)?;
    f.area_cost[1] = 1.;
    let revision = start(&mut q, &nav, &f)?;
    assert_eq!(q.advance(&nav, &f, 1, &mut Budget::new(1)).failed, 1);
    assert_eq!(q.result(&nav, 1, &revision), Err(Error::MeshChanged));
    q.remove(&revision)?;
    let h = start(&mut q, &nav, &f)?;
    assert_eq!(
        q.advance(&nav, &f, 0, &mut Budget::new(1))
            .guided_expansions,
        1
    );
    reload(&mut nav, spare)?;
    assert!(!guide.is_current(&nav));
    assert_eq!(
        q.advance(&nav, &f, 0, &mut Budget::new(20))
            .guided_expansions,
        5
    );
    assert_eq!(q.expansions(&h)?, 6);
    assert_eq!(q.result(&nav, 0, &h)?.unwrap().path, refs);
    reload(&mut nav, refs[2])?;
    assert_eq!(q.result(&nav, 0, &h), Err(Error::MeshChanged));
    q.remove(&h)?;
    let stale = start(&mut q, &nav, &f)?;
    assert_eq!(
        q.advance(&nav, &f, 0, &mut Budget::new(20))
            .guided_expansions,
        0
    );
    assert_eq!(q.result(&nav, 0, &stale)?.unwrap().path, refs);
    Ok(())
}

#[test]
fn guided_partial_and_node_exhaustion_retry_standard_search_incrementally() -> Result<(), Error> {
    use navmesh_rs::detour::RouteGuide;
    use std::sync::Arc;
    let (mut nav, refs) = street()?;
    nav.unload_tile(refs[3])?;
    let guide = Arc::new(RouteGuide::new(&nav, &[refs[0], refs[5]], 1.)?);
    let f = DefaultFilter::default();
    for max_nodes in [2, 8] {
        let mut q = PathScheduler::new(&nav, 2, max_nodes)?;
        let h = q.submit_guided(&nav, refs[0], refs[5], &START, &END, &f, 0, &guide)?;
        let full = submit(&mut q, &nav, &refs)?;
        let mut retries = 0;
        let mut resets = 0;
        for _ in 0..50 {
            if q.pending() == 0 {
                break;
            }
            let s = q.advance(&nav, &f, 0, &mut Budget::new(1));
            assert_eq!(s.turns, 1);
            assert_eq!(
                s.guide_resets + s.expansions + s.emitted + s.border_checks,
                1
            );
            retries += s.guide_fallbacks;
            resets += s.guide_resets;
        }
        assert_eq!((retries, resets), (1, 1));
        let p = q.result(&nav, 0, &h)?.unwrap();
        assert_eq!(p, q.result(&nav, 0, &full)?.unwrap());
        assert!(p.status.has_detail(Status::PARTIAL_RESULT));
        assert_eq!(p.status.has_detail(Status::OUT_OF_NODES), max_nodes == 2);
    }
    Ok(())
}

#[test]
fn reopened_gates_and_lower_costs_require_fresh_search_for_shortcuts() -> Result<(), Error> {
    let (mut nav, refs) = street()?;
    let detour = [
        cell(&mut nav, 1, 1)?,
        cell(&mut nav, 2, 1)?,
        cell(&mut nav, 3, 1)?,
    ];
    let bypass = [
        refs[0], refs[1], detour[0], detour[1], detour[2], refs[3], refs[4], refs[5],
    ];
    let mut f = DefaultFilter::default();
    let mut q = PathScheduler::new(&nav, 2, 16)?;
    nav.set_poly_area(refs[2], 1)?;
    for blocked in [true, false] {
        if blocked {
            nav.set_poly_flags(refs[2], 0)?;
        } else {
            f.area_cost[1] = 100.;
        }
        let old = submit_with_filter(&mut q, &nav, &refs, &f, 10)?;
        q.advance(&nav, &f, 10, &mut Budget::new(80));
        assert_eq!(q.result(&nav, 10, &old)?.unwrap().path, bypass);
        let query = NavMeshQuery::new(&nav, 16)?;
        if blocked {
            assert_eq!(
                query.corridor_cost(&refs, &START, &END, &f),
                Err(Error::InvalidRef)
            );
            nav.set_poly_flags(refs[2], 1)?;
        } else {
            assert_eq!(query.corridor_cost(&refs, &START, &END, &f)?, 104.);
            f.area_cost[1] = 1.;
        }
        assert_eq!(q.result(&nav, 11, &old), Err(Error::MeshChanged));
        q.remove(&old)?;
        let hint = q.submit_repair_owned(
            &nav,
            refs[0],
            refs[5],
            &START,
            &END,
            &f,
            11,
            bypass.to_vec(),
        )?;
        let fresh = submit_with_filter(&mut q, &nav, &refs, &f, 11)?;
        let s = q.advance(&nav, &f, 11, &mut Budget::new(80));
        assert_eq!((s.completed, s.revalidated), (2, 1));
        let quick = q.result(&nav, 11, &hint)?.unwrap();
        let best = q.result(&nav, 11, &fresh)?.unwrap();
        assert_eq!(quick.path, bypass);
        assert_eq!(best.path, refs);
        let query = NavMeshQuery::new(&nav, 16)?;
        let direct = query.corridor_cost(best.path, &START, &END, &f)?;
        assert_eq!(direct, 5.);
        assert!(query.corridor_cost(quick.path, &START, &END, &f)? > direct);
        assert!(query.corridor_cost(&[], &START, &END, &f).is_err());
        assert!(
            query
                .corridor_cost(&[refs[0], refs[3]], &START, &END, &f)
                .is_err()
        );
        q.remove(&hint)?;
        q.remove(&fresh)?;
    }
    Ok(())
}

fn submit_with_filter(
    q: &mut PathScheduler,
    nav: &NavMesh,
    refs: &[PolyRef; 6],
    f: &DefaultFilter,
    revision: u64,
) -> Result<PathHandle, Error> {
    q.submit(nav, refs[0], refs[5], &START, &END, f, revision)
}
