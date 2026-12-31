#![cfg(feature = "detour")]

#[path = "../examples/district/mod.rs"]
mod district;
use district::{cell, new_mesh, reload};
use navmesh_rs::detour::{
    DefaultFilter, GoalGuideBuilder, NavMesh, PathFrame, PathHandle, PathScheduler, PolyRef, Status,
};
use navmesh_rs::{Budget, Error};

const FROM: [f32; 3] = [0.5, 0., 0.5];
const TO: [f32; 3] = [5.5, 0., 0.5];

struct District {
    nav: NavMesh,
    street: [PolyRef; 6],
    spare: PolyRef,
    filter: DefaultFilter,
}

impl District {
    fn new() -> Result<Self, Error> {
        let mut nav = new_mesh(16)?;
        let mut street = [0; 6];
        for (i, p) in street.iter_mut().enumerate() {
            *p = cell(&mut nav, i as i32, 0)?;
        }
        // Two exits at the start allow edits in the middle of adoption.
        for x in 0..=3 {
            cell(&mut nav, x, 1)?;
        }
        let spare = cell(&mut nav, 9, 0)?;
        Ok(Self {
            nav,
            street,
            spare,
            filter: DefaultFilter::default(),
        })
    }

    fn scheduler(&self, nodes: usize) -> Result<PathScheduler, Error> {
        let mut q = PathScheduler::new(&self.nav, 3, nodes)?;
        q.reserve_goal_slots(2)?;
        Ok(q)
    }

    fn build(&self, max: usize) -> Result<GoalGuideBuilder, Error> {
        GoalGuideBuilder::new(&self.nav, self.street[5], &TO, &self.filter, max)
    }

    fn submit(&self, q: &mut PathScheduler, slot: usize) -> Result<PathHandle, Error> {
        q.submit_to_goal_slot(
            &self.nav,
            self.street[0],
            self.street[5],
            &FROM,
            &TO,
            &self.filter,
            0,
            slot,
        )
    }

    fn ordinary(&self, q: &mut PathScheduler) -> Result<PathHandle, Error> {
        q.submit(
            &self.nav,
            self.street[0],
            self.street[5],
            &FROM,
            &TO,
            &self.filter,
            0,
        )
    }

    fn tick(&self, q: &mut PathScheduler, path: u64, guide: u64) -> PathFrame {
        let mut p = Budget::new(path);
        let mut g = Budget::new(guide);
        let frame = q.advance_with_goals(&self.nav, &self.filter, 0, &mut p, &mut g);
        assert_eq!((frame.turns, frame.goal_steps), (p.used(), g.used()));
        assert!(p.used() <= path && g.used() <= guide);
        if frame.failed == 0 {
            assert_eq!(
                frame.turns,
                frame.expansions + frame.emitted + frame.border_checks + frame.goal_checks
            );
        }
        frame
    }
}

#[test]
fn short_trip_finishes_before_the_table_and_long_trip_adopts_one_exit_per_turn() -> Result<(), Error>
{
    let d = District::new()?;
    let mut q = d.scheduler(16)?;
    q.prepare_goal(0, d.build(32)?)?;
    let storage = q.reserved_bytes();
    let urgent = q.submit_to_goal_slot(
        &d.nav,
        d.street[4],
        d.street[5],
        &[4.5, 0., 0.5],
        &TO,
        &d.filter,
        0,
        0,
    )?;
    let long = d.submit(&mut q, 0)?;
    let plain = d.ordinary(&mut q)?;
    assert_eq!(d.tick(&mut q, 0, 0), PathFrame::default());
    for id in [&urgent, &long, &plain] {
        let s = d.tick(&mut q, 1, 1);
        assert_eq!((s.expansions, s.goal_steps), (1, 1));
        assert_eq!(q.expansions(id)?, 1);
    }
    for _ in 0..20 {
        if q.ready() != 0 {
            break;
        }
        d.tick(&mut q, 1, 1);
    }
    assert_eq!(q.next_ready().as_ref(), Some(&urgent));
    assert_eq!(q.result(&d.nav, 0, &urgent)?.unwrap().path, &d.street[4..]);
    assert!(q.prepared_goal(0)?.is_none());
    assert_eq!(q.reserved_bytes(), storage);
    let s = d.tick(&mut q, 0, 2048);
    assert_eq!((s.goals_prepared, s.turns), (1, 0));
    let before = q.expansions(&long)?;
    let first = d.tick(&mut q, 1, 0);
    assert_eq!((first.goal_checks, first.goal_adoptions), (1, 0));
    assert_eq!(d.tick(&mut q, 1, 0).expansions, 1);
    let second = d.tick(&mut q, 1, 0);
    assert_eq!((second.goal_checks, second.goal_adoptions), (1, 1));
    let done = d.tick(&mut q, 128, 0);
    assert_eq!((done.goal_routes, done.completed), (1, 2));
    assert_eq!(q.expansions(&long)?, before);
    assert_eq!(q.result(&d.nav, 0, &long)?.unwrap().path, d.street);
    assert_eq!(q.result(&d.nav, 0, &plain)?.unwrap().path, d.street);
    assert_eq!(q.result(&d.nav, 0, &urgent)?.unwrap().path, &d.street[4..]);
    q.remove(&urgent)?;
    let warm = d.submit(&mut q, 0)?;
    let done = d.tick(&mut q, 6, 0);
    assert_eq!((done.goal_routes, done.goal_checks), (1, 0));
    assert_eq!(q.expansions(&warm)?, 0);
    Ok(())
}

#[test]
fn tiny_preparation_slices_rotate_and_charge_failures_and_publication() -> Result<(), Error> {
    let d = District::new()?;
    let mut q = d.scheduler(16)?;
    assert!(q.reserve_goal_slots(1).is_err());
    assert_eq!(d.submit(&mut q, 2), Err(Error::InvalidRef));
    let work = d.build(32)?;
    let mut finished = d.build(32)?;
    assert!(
        finished
            .advance(&d.nav, &mut Budget::unlimited())?
            .is_done()
    );
    q.prepare_goal(0, work)?;
    q.prepare_goal(1, finished)?;
    assert_eq!(q.pending_goals(), 2);
    assert_eq!(d.tick(&mut q, 0, 1).goals_prepared, 0);
    assert_eq!(d.tick(&mut q, 0, 1).goals_prepared, 1);
    assert!(q.prepared_goal(0)?.is_none() && q.prepared_goal(1)?.is_some());
    q.prepare_goal(0, d.build(1)?)?;
    let id = d.submit(&mut q, 0)?;
    let s = d.tick(&mut q, 1, 2048);
    assert_eq!((s.goals_failed, s.expansions, q.pending_goals()), (1, 1, 0));
    assert!(matches!(q.prepared_goal(0), Err(Error::LimitExceeded)));
    let late = d.submit(&mut q, 0)?;
    let s = d.tick(&mut q, 64, 2048);
    assert_eq!((s.completed, s.goal_checks, s.goal_steps), (2, 0, 0));
    assert_eq!(q.result(&d.nav, 0, &id)?, q.result(&d.nav, 0, &late)?);
    Ok(())
}

#[test]
fn cancellation_replacement_and_path_slot_reuse_do_not_redirect_existing_jobs() -> Result<(), Error>
{
    let d = District::new()?;
    let mut q = d.scheduler(16)?;
    q.prepare_goal(0, d.build(32)?)?;
    q.prepare_goal(1, d.build(32)?)?;
    let old = d.submit(&mut q, 0)?;
    let removed = d.submit(&mut q, 1)?;
    let cancelled = d.submit(&mut q, 1)?;
    q.remove(&removed)?;
    let reused = d.ordinary(&mut q)?;
    q.clear_goal(1)?;
    q.prepare_goal(0, d.build(32)?)?;
    assert_eq!(q.pending_goals(), 1);
    assert_eq!(d.tick(&mut q, 0, 2048).goals_prepared, 1);
    let s = d.tick(&mut q, 128, 0);
    assert_eq!((s.goal_checks, s.goal_routes, s.completed), (0, 0, 3));
    for id in [&old, &cancelled, &reused] {
        assert_eq!(q.result(&d.nav, 0, id)?.unwrap().path, d.street);
    }
    assert_eq!(q.result(&d.nav, 0, &removed), Err(Error::InvalidRef));
    Ok(())
}

#[test]
fn stale_table_during_exit_checks_keeps_the_ordinary_frontier_but_adoption_is_strict()
-> Result<(), Error> {
    for when in [0, 1, 2, 8] {
        let mut d = District::new()?;
        let mut q = d.scheduler(16)?;
        q.prepare_goal(0, d.build(32)?)?;
        let id = d.submit(&mut q, 0)?;
        assert_eq!(
            d.tick(&mut q, 1, if when == 0 { 1 } else { 2048 })
                .expansions,
            1
        );
        let s = d.tick(&mut q, when, 0);
        assert_eq!(s.goal_adoptions, usize::from(when >= 2));
        reload(&mut d.nav, d.spare)?;
        let s = d.tick(&mut q, 64, 2048);
        assert_eq!(s.goals_failed, usize::from(when == 0));
        if when >= 2 {
            assert_eq!(q.result(&d.nav, 0, &id), Err(Error::MeshChanged));
        } else {
            assert_eq!((s.goal_adoptions, s.goal_routes), (0, 0));
            let ordinary = d.ordinary(&mut q)?;
            d.tick(&mut q, 64, 0);
            assert_eq!(q.result(&d.nav, 0, &id)?, q.result(&d.nav, 0, &ordinary)?);
            assert_eq!(q.expansions(&id)?, q.expansions(&ordinary)?);
        }
    }
    Ok(())
}

#[test]
fn touched_removal_and_filter_revision_fail_without_publishing_a_stale_route() -> Result<(), Error>
{
    for changed_filter in [false, true] {
        let mut d = District::new()?;
        let mut q = d.scheduler(16)?;
        q.prepare_goal(0, d.build(32)?)?;
        let id = d.submit(&mut q, 0)?;
        d.tick(&mut q, 1, 1);
        if changed_filter {
            d.filter.area_cost[0] = 1.25;
        } else {
            reload(&mut d.nav, d.street[1])?;
        }
        let rev = u64::from(changed_filter);
        let s = q.advance_with_goals(
            &d.nav,
            &d.filter,
            rev,
            &mut Budget::new(1),
            &mut Budget::new(1),
        );
        assert_eq!((s.failed, s.goals_failed, s.goal_steps), (1, 1, 1));
        assert!(matches!(q.prepared_goal(0), Err(Error::MeshChanged)));
        assert_eq!(q.result(&d.nav, rev, &id), Err(Error::MeshChanged));
    }
    Ok(())
}

#[test]
fn disconnected_and_capacity_limited_jobs_keep_ordinary_partial_diagnostics() -> Result<(), Error> {
    for nodes in [5, 16] {
        let mut d = District::new()?;
        if nodes == 16 {
            d.nav.unload_tile(d.street[4])?;
        }
        let mut q = d.scheduler(nodes)?;
        q.prepare_goal(0, d.build(32)?)?;
        let pending = d.submit(&mut q, 0)?;
        let plain = d.ordinary(&mut q)?;
        d.tick(&mut q, 2, 2048);
        let done = d.tick(&mut q, 128, 0);
        assert_eq!(
            (done.goal_checks, done.goal_adoptions, done.completed),
            (2, 0, 2)
        );
        let p = q.result(&d.nav, 0, &pending)?.unwrap();
        assert_eq!(p, q.result(&d.nav, 0, &plain)?.unwrap());
        assert_eq!(q.expansions(&pending)?, q.expansions(&plain)?);
        assert!(p.status.has_detail(if nodes == 5 {
            Status::OUT_OF_NODES
        } else {
            Status::UNLOADED_BORDER
        }));
    }
    Ok(())
}

#[test]
fn refreshed_slots_find_a_cheaper_path_and_ready_jobs_do_not_switch() -> Result<(), Error> {
    let mut d = District::new()?;
    d.nav.set_poly_area(d.street[2], 1)?;
    let mut q = d.scheduler(16)?;
    q.prepare_goal(0, d.build(32)?)?;
    d.tick(&mut q, 0, 2048);
    let old = q.prepared_goal(0)?.unwrap().clone();
    d.filter.area_cost[1] = 100.;
    q.prepare_goal(0, GoalGuideBuilder::refresh(&d.nav, old, &d.filter, 32)?)?;
    let id = d.submit(&mut q, 0)?;
    let first = d.tick(&mut q, 1, 2048);
    assert_eq!((first.expansions, first.goals_prepared), (1, 1));
    let s = d.tick(&mut q, 32, 0);
    assert_eq!((s.goal_routes, s.goal_adoptions), (1, 1));
    assert!(
        !q.result(&d.nav, 0, &id)?
            .unwrap()
            .path
            .contains(&d.street[2])
    );
    q.clear_goal(0)?;
    assert!(q.result(&d.nav, 0, &id)?.is_some());
    Ok(())
}

#[test]
fn late_urgent_job_alternates_with_existing_quantum_during_build() -> Result<(), Error> {
    let d = District::new()?;
    let mut q = PathScheduler::new(&d.nav, 33, 16)?;
    q.reserve_goal_slots(1)?;
    q.prepare_goal(0, d.build(32)?)?;
    q.set_quantum(3)?;
    let older = (0..32)
        .map(|_| d.ordinary(&mut q))
        .collect::<Result<Vec<_>, _>>()?;
    assert_eq!(d.tick(&mut q, 2, 1).expansions, 2);
    let late = d.submit(&mut q, 0)?;
    assert!(q.boost_urgent(&late, 64)?);
    assert!(!q.boost_urgent(&older[4], 1)?);
    assert_eq!(d.tick(&mut q, 0, 0), PathFrame::default());
    let first = d.tick(&mut q, 4, 1);
    assert_eq!((first.urgent_turns, first.expansions), (2, 4));
    assert_eq!(q.expansions(&late)?, 2);
    assert_eq!(q.expansions(&older[0])?, 3);
    assert_eq!(q.expansions(&older[1])?, 1);
    let s = d.tick(&mut q, 32, 1);
    assert!(s.urgent_turns > 0 && s.urgent_turns <= 16);
    assert_eq!(q.next_ready().as_ref(), Some(&late));
    assert_eq!(q.result(&d.nav, 0, &late)?.unwrap().path, d.street);
    assert_eq!((q.pending(), q.pending_goals()), (32, 1));
    assert!(!q.boost_urgent(&late, 1)?);
    assert!(q.boost_urgent(&older[31], 1)?);
    assert_eq!(d.tick(&mut q, 2048, 2048).completed, 32);
    Ok(())
}

#[test]
fn repeated_boosts_and_slot_reuse_cannot_starve_the_regular_queue() -> Result<(), Error> {
    let d = District::new()?;
    let mut q = d.scheduler(16)?;
    let old = d.ordinary(&mut q)?;
    let other = d.ordinary(&mut q)?;
    let mut urgent = d.ordinary(&mut q)?;
    assert!(q.boost_urgent(&urgent, 0).is_err());
    for iteration in 0..4 {
        assert!(q.boost_urgent(&urgent, if iteration % 2 == 0 { 1 } else { 10 })?);
        assert_eq!(d.tick(&mut q, 1, 0).urgent_turns, 1);
        q.remove(&urgent)?;
        assert_eq!(q.boost_urgent(&urgent, 1), Err(Error::InvalidRef));
        urgent = d.ordinary(&mut q)?;
        assert!(q.boost_urgent(&urgent, 1)?);
        let s = q.advance(&d.nav, &d.filter, 0, &mut Budget::new(1));
        assert_eq!((s.urgent_turns, s.expansions), (0, 1));
        assert_eq!(q.expansions(&urgent)?, 0);
        q.remove(&urgent)?;
        urgent = d.ordinary(&mut q)?;
    }
    assert_eq!((q.expansions(&old)?, q.expansions(&other)?), (2, 2));
    assert!(q.boost_urgent(&urgent, 1)?);
    let s = d.tick(&mut q, 4, 0);
    assert_eq!(s.urgent_turns, 1);
    assert!(q.boost_urgent(&old, 1)?);
    Ok(())
}
