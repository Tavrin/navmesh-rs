//! Exercises the public API with detour alone. Each step releases the mesh.
#![cfg(feature = "detour")]

#[path = "../examples/hall/mod.rs"]
mod hall;
#[path = "common/island.rs"]
mod island;

use hall::{END, START};
use navmesh_rs::detour::*;
use navmesh_rs::{Budget, Error, Limits, Progress, UpstreamFixes};

struct Walker {
    avoid: Option<PolyRef>,
}

impl QueryFilter for Walker {
    fn pass_filter(&self, r: PolyRef, _tile: &MeshTile, poly: &Poly) -> bool {
        self.avoid != Some(r) && poly.flags & 1 != 0
    }

    fn cost(
        &self,
        a: &[f32; 3],
        b: &[f32; 3],
        prev: Option<(PolyRef, &MeshTile, &Poly)>,
        cur: (PolyRef, &MeshTile, &Poly),
        next: Option<(PolyRef, &MeshTile, &Poly)>,
    ) -> f32 {
        1.5 * DefaultFilter::default().cost(a, b, prev, cur, next)
    }
}

fn start_path(q: &mut NavMeshQuery, start: PolyRef, filter: &dyn QueryFilter) {
    let status = q
        .init_sliced_find_path(start, start + 3, &START, &END, filter, 0)
        .unwrap();
    assert!(status.is_in_progress());
}

#[test]
fn interleaved_jobs_match_uninterrupted_searches() -> Result<(), Error> {
    let (nav, start) = hall::build()?;
    for (capacity, avoid, limit) in [
        (16, None, 16),
        (16, None, 2),
        (2, None, 16),
        (16, Some(start + 2), 16),
    ] {
        let filter = Walker { avoid };
        let mut plain = NavMeshQuery::new(&nav, capacity)?;
        let mut corridor = Vec::new();
        start_path(&mut plain, start, &filter);
        let (expected, work) = plain.update_sliced_find_path(32, &filter)?;
        let path_status = plain.finalize_sliced_find_path(&filter, &mut corridor, limit)?;
        let mut nearby = Vec::new();
        let circle_status =
            plain.find_polys_around_circle(start, &START, 4., &filter, &mut nearby, limit)?;
        assert_eq!(
            path_status.has_detail(Status::PARTIAL_RESULT),
            avoid.is_some() || capacity == 2
        );
        assert_eq!(path_status.has_detail(Status::OUT_OF_NODES), capacity == 2);
        assert_eq!(
            circle_status.has_detail(Status::OUT_OF_NODES),
            capacity == 2
        );
        assert_eq!(
            circle_status.has_detail(Status::BUFFER_TOO_SMALL),
            limit == 2
        );

        for step in [1, 2, 8] {
            let mut point = DetachedQuery::new(&nav, capacity)?;
            let mut radius = DetachedQuery::new(&nav, capacity)?;
            let mut q = point.attach(&nav, 1)?;
            start_path(&mut q, start, &filter);
            q.detach();
            let mut circle = radius
                .attach(&nav, 1)?
                .begin_polys_around_circle(start, &START, 4., limit)?;
            let mut expanded = 0;
            let mut finished = false;
            for allowance in [0, step, step, step, step] {
                let mut q = point.attach(&nav, 1)?;
                let (status, used) = q.update_sliced_find_path(allowance, &filter)?;
                assert!(used <= allowance);
                expanded += used;
                q.detach();
                let mut budget = Budget::new(allowance as u64);
                let mut q = radius.attach(&nav, 1)?;
                let progress = circle.resume(&mut q, &filter, &mut budget)?;
                assert!(budget.used() <= allowance as u64);
                if allowance == 0 {
                    assert!(status.is_in_progress());
                    assert_eq!(progress, Progress::Exhausted);
                    assert!(circle.results().is_empty());
                }
                if !status.is_in_progress() && progress == Progress::Done {
                    assert_eq!(status, expected);
                    finished = true;
                    break;
                }
            }
            assert!(finished);
            assert_eq!(expanded, work);
            assert_eq!(circle.results(), nearby);
            assert_eq!(circle.status(), circle_status);
            let mut path = Vec::new();
            assert_eq!(
                point
                    .attach(&nav, 1)?
                    .finalize_sliced_find_path(&filter, &mut path, limit)?,
                path_status
            );
            assert_eq!(path, corridor);
            if capacity > 2 && limit > 2 && avoid.is_none() {
                let q = radius.attach(&nav, 1)?;
                assert_eq!(circle.path_to(&q, start + 3, &mut path, limit)?, Status::OK);
                assert_eq!(path, [start, start + 1, start + 2, start + 3]);
            }
        }
    }
    Ok(())
}

#[test]
fn moves_survive_and_clones_cannot_impersonate_the_owner() -> Result<(), Error> {
    let (nav, start) = hall::build()?;
    let filter = DefaultFilter::default();
    let mut slot = DetachedQuery::new(&nav, 16)?;
    let mut q = slot.attach(&nav, 2)?;
    start_path(&mut q, start, &filter);
    let mut circle = q.begin_polys_around_circle(start, &START, 4., 16)?;
    q.detach();
    let nav = Box::new(nav);
    let other = (*nav).clone();
    assert!(matches!(slot.attach(&other, 2), Err(Error::MeshChanged)));
    let mut spare = DetachedQuery::new(&other, 16)?;
    let mut wrong = spare.attach(&other, 2)?;
    let mut budget = Budget::new(1);
    assert_eq!(
        circle.resume(&mut wrong, &filter, &mut budget),
        Err(Error::MeshChanged)
    );
    assert_eq!(budget.used(), 0);
    let mut q = slot.attach(&nav, 2)?;
    assert_eq!(
        circle.resume(&mut q, &filter, &mut budget)?,
        Progress::Exhausted
    );
    assert_eq!(q.update_sliced_find_path(16, &filter)?.0, Status::OK);
    let mut path = Vec::new();
    assert_eq!(
        q.finalize_sliced_find_path(&filter, &mut path, 16)?,
        Status::OK
    );
    assert_eq!(path.last(), Some(&(start + 3)));
    Ok(())
}

#[test]
fn filter_change_requires_restart_and_cancel_retains_capacity() -> Result<(), Error> {
    let (nav, start) = hall::build()?;
    let initial = Walker { avoid: None };
    let changed = Walker {
        avoid: Some(start + 1),
    };
    let mut slot = DetachedQuery::new(&nav, 32)?;
    assert!(matches!(
        slot.attach(&nav, u64::MAX),
        Err(Error::MeshChanged)
    ));
    let mut q = slot.attach(&nav, 1)?;
    q.set_fixes(UpstreamFixes::SLICED_CROSS_SIDE);
    start_path(&mut q, start, &initial);
    q.update_sliced_find_path(1, &initial)?;
    assert!(q.is_in_closed_list(start));
    let mut circle = q.begin_polys_around_circle(start, &START, 4., 16)?;
    q.detach();
    assert!(matches!(slot.attach(&nav, 2), Err(Error::MeshChanged)));
    slot.reset();
    let mut q = slot.attach(&nav, 2)?;
    assert_eq!(q.max_nodes(), 32);
    assert_eq!(q.fixes(), UpstreamFixes::SLICED_CROSS_SIDE);
    assert!(!q.is_in_closed_list(start));
    assert_eq!(
        circle.resume(&mut q, &changed, &mut Budget::new(1)),
        Err(Error::MeshChanged)
    );
    start_path(&mut q, start, &changed);
    assert!(!q.update_sliced_find_path(8, &changed)?.0.is_in_progress());
    let mut path = Vec::new();
    let status = q.finalize_sliced_find_path(&changed, &mut path, 8)?;
    assert!(status.has_detail(Status::PARTIAL_RESULT));
    assert!(!status.has_detail(Status::OUT_OF_NODES));
    assert_eq!(path, [start]);
    q.detach();
    slot.reset();
    let other = nav.clone();
    assert_eq!(slot.attach(&other, 3)?.max_nodes(), 32);
    Ok(())
}

fn invalidates(
    mut nav: NavMesh,
    start: PolyRef,
    edit: impl FnOnce(&mut NavMesh) -> Result<(), Error>,
) -> Result<(), Error> {
    let filter = DefaultFilter::default();
    let mut streaming = DetachedQuery::new(&nav, 16)?;
    let mut step = streaming.attach_streaming(&nav, 0)?;
    start_path(&mut step, start, &filter);
    step.update_sliced_find_path(1, &filter)?;
    step.detach();
    let mut slot = DetachedQuery::new(&nav, 16)?;
    let mut q = slot.attach(&nav, 0)?;
    start_path(&mut q, start, &filter);
    q.update_sliced_find_path(1, &filter)?;
    let mut circle = q.begin_polys_around_circle(start, &START, 4., 16)?;
    circle.resume(&mut q, &filter, &mut Budget::new(1))?;
    q.detach();
    edit(&mut nav)?;
    assert!(matches!(slot.attach(&nav, 0), Err(Error::MeshChanged)));
    slot.reset();
    let mut q = slot.attach(&nav, 0)?;
    let mut budget = Budget::new(1);
    assert_eq!(
        circle.resume(&mut q, &filter, &mut budget),
        Err(Error::MeshChanged)
    );
    assert_eq!(budget.used(), 0);
    assert_eq!(
        circle.path_to(&q, start, &mut Vec::new(), 8),
        Err(Error::MeshChanged)
    );
    q.detach();
    reject_streaming(&mut streaming, &nav, 0);
    // An unrelated structural edit cannot hide an intervening rule edit.
    add_panel(&mut nav, 9)?;
    reject_streaming(&mut streaming, &nav, 0);
    Ok(())
}

#[test]
fn effective_and_structural_edits_reject_old_searches() -> Result<(), Error> {
    let (nav, start) = hall::build()?;
    invalidates(nav.clone(), start, |n| n.set_poly_area(start + 1, 2))?;
    invalidates(nav.clone(), start, |n| n.set_poly_flags(start + 1, 0))?;
    invalidates(nav.clone(), start, |n| {
        let tile = prepare_tile(n.params(), Limits::UNLIMITED, hall::tile(3)?)?;
        assert!(matches!(n.replace_tile(tile)?, Replaced::Replaced { .. }));
        Ok(())
    })?;
    invalidates(nav.clone(), start, |n| {
        n.set_global_off_mesh_links(true);
        n.set_global_off_mesh_links(false);
        Ok(())
    })?;
    invalidates(nav, start, |n| {
        n.mark_known(TileKey { x: 1, y: 0 }, 1);
        Ok(())
    })
}

#[test]
fn disabling_a_runtime_link_invalidates_active_jobs() -> Result<(), Error> {
    let (mut nav, start) = hall::build()?;
    nav.set_link_layer(Some(1))?;
    let id = LinkId(5);
    assert!(
        nav.add_runtime_link(LinkSpec::new(id, START, END, 0.2), true)?
            .is_traversable()
    );
    invalidates(nav, start, |n| {
        n.set_runtime_link_enabled(id, false)?;
        Ok(())
    })
}

#[test]
fn pending_runtime_link_edits_also_invalidate_streaming_jobs() -> Result<(), Error> {
    let (mut nav, start) = hall::build()?;
    nav.set_link_layer(Some(1))?;
    let id = LinkId(17);
    let far = [24.5, 0., 0.5];
    let report = nav.add_runtime_link(LinkSpec::new(id, START, far, 0.2), true)?;
    assert!(!report.is_traversable());
    invalidates(nav, start, |n| {
        assert!(!n.set_runtime_link_enabled(id, false)?.is_traversable());
        Ok(())
    })
}

#[cfg(feature = "dynamic")]
#[test]
fn closing_a_dynamic_gate_invalidates_active_jobs() -> Result<(), Error> {
    use navmesh_rs::dynamic::{DynamicLayer, Effect, ModifierId, ModifierSpec, Selector};
    let (mut nav, start) = hall::build()?;
    let mut layer = DynamicLayer::new(1, Limits::UNLIMITED)?;
    let gate = ModifierId(0);
    layer.upsert(ModifierSpec::new(
        gate,
        Selector::Prism {
            verts_xz: vec![[1.1, 0.1], [1.9, 0.1], [1.9, 0.9], [1.1, 0.9]],
            ymin: -1.,
            ymax: 1.,
            area: None,
        },
        Effect::ClearFlags(u16::MAX),
    ))?;
    nav.set_dynamic_layer(Some(layer));
    invalidates(nav, start, |n| {
        assert!(n.set_modifier_enabled(gate, true)?);
        assert_eq!(n.poly_flags(start + 1)?, 0);
        Ok(())
    })
}

#[test]
fn checked_tokens_cannot_resume_on_plain_queries() -> Result<(), Error> {
    let (nav, start) = hall::build()?;
    let mut slot = DetachedQuery::new(&nav, 16)?;
    let mut q = slot.attach(&nav, 0)?;
    let filter = DefaultFilter::default();
    let mut circle = q.begin_polys_around_circle(start, &START, 4., 16)?;
    let mut any = AnyAngleSearch::begin(
        &q,
        AnyAnglePoint {
            polygon: start,
            position: START,
        },
        AnyAnglePoint {
            polygon: start + 3,
            position: END,
        },
        &filter,
    )?;
    q.detach();
    let mut plain = NavMeshQuery::new(&nav, 16)?;
    let mut budget = Budget::new(2);
    assert_eq!(
        circle.resume(&mut plain, &filter, &mut budget),
        Err(Error::MeshChanged)
    );
    assert_eq!(any.resume(&plain, &mut budget), Err(Error::MeshChanged));
    assert_eq!(budget.used(), 0);
    Ok(())
}

#[test]
fn idle_storage_cannot_return_a_null_corridor() -> Result<(), Error> {
    let (nav, start) = hall::build()?;
    let filter = DefaultFilter::default();
    let mut slot = DetachedQuery::new(&nav, 16)?;
    let mut path = vec![start];
    let mut check_idle = |q: &mut NavMeshQuery| {
        assert!(matches!(
            q.update_sliced_find_path(1, &filter),
            Err(Error::InvalidParameter(_))
        ));
        assert!(matches!(
            q.finalize_sliced_find_path(&filter, &mut path, 4),
            Err(Error::InvalidParameter(_))
        ));
        assert!(path.is_empty());
        assert!(matches!(
            q.finalize_sliced_find_path_partial(&filter, &[start], &mut path, 4),
            Err(Error::InvalidParameter(_))
        ));
        assert!(path.is_empty());
    };
    let mut q = slot.attach(&nav, 0)?;
    check_idle(&mut q);
    start_path(&mut q, start, &filter);
    q.detach();
    slot.reset();
    let mut q = slot.attach(&nav, 0)?;
    check_idle(&mut q);
    // A real zero-length query remains a valid one-polygon corridor.
    assert_eq!(
        q.init_sliced_find_path(start, start, &START, &START, &filter, 0)?,
        Status::OK
    );
    let mut result = Vec::new();
    assert_eq!(
        q.finalize_sliced_find_path(&filter, &mut result, 4)?,
        Status::OK
    );
    assert_eq!(result, [start]);
    check_idle(&mut q);
    Ok(())
}

#[test]
fn pending_finalization_checks_for_gate_edits() -> Result<(), Error> {
    let (mut nav, start) = hall::build()?;
    let filter = DefaultFilter::default();
    let mut slot = DetachedQuery::new(&nav, 16)?;
    let mut q = slot.attach(&nav, 3)?;
    start_path(&mut q, start, &filter);
    assert_eq!(q.update_sliced_find_path(16, &filter)?.0, Status::OK);
    q.detach();
    nav.set_poly_flags(start + 1, 0)?;
    assert!(matches!(slot.attach(&nav, 3), Err(Error::MeshChanged)));
    Ok(())
}

#[test]
fn ordinary_tokens_track_owner_without_adding_strict_revision_checks() -> Result<(), Error> {
    let (mut nav, start) = hall::build()?;
    let filter = DefaultFilter::default();
    let mut token =
        NavMeshQuery::new(&nav, 16)?.begin_polys_around_circle(start, &START, 4., 16)?;
    nav.set_poly_area(start + 2, 1)?;
    let mut budget = Budget::new(1);
    let mut q = NavMeshQuery::new(&nav, 16)?;
    assert_eq!(
        token.resume(&mut q, &filter, &mut budget)?,
        Progress::Exhausted
    );
    // Replacing a mesh in place must not make its old tokens usable.
    nav = nav.clone();
    let mut q = NavMeshQuery::new(&nav, 16)?;
    assert!(matches!(
        token.resume(&mut q, &filter, &mut Budget::new(1)),
        Err(Error::InvalidParameter(_))
    ));
    Ok(())
}

#[test]
fn active_path_reserves_its_pool_but_allows_independent_search_tokens() -> Result<(), Error> {
    let (nav, start) = hall::build()?;
    let end = start + 3;
    let filter = DefaultFilter::default();
    let mut slot = DetachedQuery::new(&nav, 16)?;
    let mut q = slot.attach(&nav, 0)?;
    start_path(&mut q, start, &filter);
    assert!(q.update_sliced_find_path(1, &filter)?.0.is_in_progress());
    q.detach();
    let mut path = Vec::new();
    let mut results = Vec::new();
    // Try to replace the first polygon with the opposite end of the hall
    // both mid-search and after expansion while finalization is pending.
    for finished in [false, true] {
        let mut q = slot.attach(&nav, 0)?;
        assert!(matches!(
            q.find_path(end, start, &END, &START, &filter, &mut path, 8),
            Err(Error::InvalidParameter(_))
        ));
        assert!(matches!(
            q.find_random_point_around_circle(end, &END, 4., &filter, &mut || 0.5),
            Err(Error::InvalidParameter(_))
        ));
        assert!(matches!(
            q.find_polys_around_circle(end, &END, 4., &filter, &mut results, 8),
            Err(Error::InvalidParameter(_))
        ));
        assert!(matches!(
            q.find_distance_to_wall(end, &END, 4., &filter),
            Err(Error::InvalidParameter(_))
        ));
        assert!(matches!(
            q.init_sliced_find_path(end, start, &END, &START, &filter, 0),
            Err(Error::InvalidParameter(_))
        ));
        let mut circle = q.begin_polys_around_circle(end, &END, 4., 8)?;
        let mut wall = q.begin_distance_to_wall(end, &END, 4.)?;
        q.detach();
        let mut q = slot.attach(&nav, 0)?;
        assert_eq!(
            circle.resume(&mut q, &filter, &mut Budget::new(8))?,
            Progress::Done
        );
        assert_eq!(circle.results()[0].0, end);
        assert_eq!(
            wall.resume(&mut q, &filter, &mut Budget::new(8))?,
            Progress::Done
        );
        let (status, used) = q.update_sliced_find_path(8, &filter)?;
        assert_eq!(status, Status::OK);
        assert_eq!(used, if finished { 0 } else { 3 });
    }
    let mut q = slot.attach(&nav, 0)?;
    assert_eq!(
        q.finalize_sliced_find_path(&filter, &mut path, 8)?,
        Status::OK
    );
    assert_eq!(path, [start, start + 1, start + 2, end]);
    assert_eq!(
        q.find_path(end, start, &END, &START, &filter, &mut path, 8)?,
        Status::OK
    );
    assert_eq!(path, [end, start + 2, start + 1, start]);
    // The existing borrowed API still permits replacing a sliced search.
    let mut plain = NavMeshQuery::new(&nav, 16)?;
    start_path(&mut plain, start, &filter);
    assert_eq!(
        plain.find_path(end, start, &END, &START, &filter, &mut path, 8)?,
        Status::OK
    );
    Ok(())
}

// A one-polygon tile with west and east portals. Four such tiles make a
// hall with independently streamable endpoints and intermediate polygons.
fn add_panel(nav: &mut NavMesh, x: i32) -> Result<PolyRef, Error> {
    let width = nav.params().tile_width;
    let w = width as u16;
    let left = x as f32 * width;
    let data = create_nav_mesh_data(&NavMeshCreateParams {
        verts: &[0, 0, 0, 0, 0, 1, w, 0, 1, w, 0, 0],
        vert_count: 4,
        polys: &[0, 1, 2, 3, 0x8000, u16::MAX, 0x8002, u16::MAX],
        poly_flags: &[1],
        poly_areas: &[0],
        poly_count: 1,
        nvp: 4,
        tile_x: x,
        bmin: [left, 0., 0.],
        bmax: [left + width, 1., 1.],
        cs: 1.,
        ch: 1.,
        walkable_climb: 0.5,
        walkable_height: 2.,
        walkable_radius: 0.2,
        ..Default::default()
    })?;
    nav.commit(prepare_tile(nav.params(), Limits::UNLIMITED, data)?)
}

fn strip() -> Result<(NavMesh, [PolyRef; 4]), Error> {
    let mut nav = NavMesh::new(&NavMeshParams {
        orig: [0.; 3],
        tile_width: 1.,
        tile_height: 1.,
        max_tiles: 8,
        max_polys: 16,
    })?;
    let mut refs = [0; 4];
    for (x, r) in refs.iter_mut().enumerate() {
        *r = add_panel(&mut nav, x as i32)?;
    }
    Ok((nav, refs))
}

fn job(nav: &NavMesh, refs: &[PolyRef; 4], steps: usize) -> Result<DetachedQuery, Error> {
    let filter = DefaultFilter::default();
    let mut slot = DetachedQuery::new(nav, 16)?;
    let mut q = slot.attach_streaming(nav, 7)?;
    q.init_sliced_find_path(refs[0], refs[3], &START, &END, &filter, 0)?;
    let (status, used) = q.update_sliced_find_path(steps, &filter)?;
    assert_eq!(used, steps.min(4));
    assert_eq!(status.is_in_progress(), steps < 4);
    q.detach();
    Ok(slot)
}

fn reject_streaming(slot: &mut DetachedQuery, nav: &NavMesh, revision: u64) {
    assert!(matches!(
        slot.attach_streaming(nav, revision),
        Err(Error::MeshChanged)
    ));
}

#[test]
fn streaming_survives_unrelated_edits_through_both_finalizers() -> Result<(), Error> {
    for partial in [false, true] {
        let (mut nav, refs) = strip()?;
        let filter = DefaultFilter::default();
        let mut slot = job(&nav, &refs, 1)?;
        let spare = add_panel(&mut nav, 10)?;
        reject_streaming(&mut slot, &nav.clone(), 7);
        reject_streaming(&mut slot, &nav, 8);
        reject_streaming(&mut slot, &nav, u64::MAX);
        let mut nav = Box::new(nav);
        let mut q = slot.attach_streaming(&nav, 7)?;
        assert_eq!(q.update_sliced_find_path(1, &filter)?.1, 1);
        q.detach();
        nav.remove_tile(spare)?;
        let mut q = slot.attach_streaming(&nav, 7)?;
        assert_eq!(q.update_sliced_find_path(8, &filter)?, (Status::OK, 2));
        q.detach();
        let extra = add_panel(&mut nav, 12)?;
        let mut q = slot.attach_streaming(&nav, 7)?;
        let mut path = Vec::new();
        let status = if partial {
            q.finalize_sliced_find_path_partial(&filter, &refs, &mut path, 8)?
        } else {
            q.finalize_sliced_find_path(&filter, &mut path, 8)?
        };
        assert_eq!(status, Status::OK);
        assert_eq!(path, refs);
        q.detach();
        nav.remove_tile(extra)?;
        reject_streaming(&mut slot, &nav, 7); // finalized pool
        slot.reset();
        assert_eq!(slot.attach(&nav, 8)?.max_nodes(), 16);
    }
    Ok(())
}

#[test]
fn streaming_rejects_lost_frontier_endpoints_and_completed_paths() -> Result<(), Error> {
    // At one expansion the second tile is queued and the goal is undiscovered.
    for (steps, index) in [(0, 0), (1, 1), (1, 3), (4, 2)] {
        let (mut nav, refs) = strip()?;
        let mut slot = job(&nav, &refs, steps)?;
        let tile = nav.unload_tile(refs[index])?;
        reject_streaming(&mut slot, &nav, 7);
        let prepared = prepare_tile(nav.params(), Limits::UNLIMITED, tile.bytes)?;
        assert_eq!(nav.commit_with_state(prepared, &tile.state)?, refs[index]);
        reject_streaming(&mut slot, &nav, 7); // same ref, removal still matters
    }
    let (mut nav, refs) = strip()?;
    let mut slot = job(&nav, &refs, 4)?;
    nav.remove_tile(refs[2])?;
    add_panel(&mut nav, 11)?; // reuse a slot with a different salt
    reject_streaming(&mut slot, &nav, 7);
    Ok(())
}

#[test]
fn streaming_does_not_relax_tokens_or_other_search_modes() -> Result<(), Error> {
    let (mut nav, refs) = strip()?;
    let filter = DefaultFilter::default();
    let mut slot = job(&nav, &refs, 1)?;
    let mut token = slot
        .attach_streaming(&nav, 7)?
        .begin_polys_around_circle(refs[0], &START, 5., 8)?;
    let mut any = DetachedQuery::new(&nav, 16)?;
    any.attach_streaming(&nav, 7)?.init_sliced_find_path(
        refs[0],
        refs[3],
        &START,
        &END,
        &filter,
        FINDPATH_ANY_ANGLE,
    )?;
    let mut strict = DetachedQuery::new(&nav, 16)?;
    strict
        .attach(&nav, 7)?
        .init_sliced_find_path(refs[0], refs[3], &START, &END, &filter, 0)?;
    let mut idle = DetachedQuery::new(&nav, 16)?;
    idle.attach_streaming(&nav, 7)?.detach();
    // Attachment policy follows the query if users swap the deref targets.
    {
        let mut s = slot.attach_streaming(&nav, 7)?;
        let mut q = strict.attach(&nav, 7)?;
        std::mem::swap(&mut *s, &mut *q);
    }
    add_panel(&mut nav, 9)?;
    reject_streaming(&mut idle, &nav, 7);
    reject_streaming(&mut any, &nav, 7);
    reject_streaming(&mut slot, &nav, 7);
    assert!(matches!(slot.attach(&nav, 7), Err(Error::MeshChanged)));
    let mut q = strict.attach_streaming(&nav, 7)?;
    let mut budget = Budget::new(1);
    assert_eq!(
        token.resume(&mut q, &filter, &mut budget),
        Err(Error::MeshChanged)
    );
    assert_eq!(budget.used(), 0);
    assert_eq!(
        token.path_to(&q, refs[0], &mut Vec::new(), 8),
        Err(Error::MeshChanged)
    );
    assert_eq!(q.update_sliced_find_path(8, &filter)?, (Status::OK, 3));
    Ok(())
}

#[test]
fn streaming_single_polygon_ignores_old_pool_but_checks_its_own_endpoint() -> Result<(), Error> {
    let (mut nav, refs) = strip()?;
    let filter = DefaultFilter::default();
    let mut slot = job(&nav, &refs, 4)?;
    let mut q = slot.attach_streaming(&nav, 7)?;
    q.finalize_sliced_find_path(&filter, &mut Vec::new(), 8)?;
    assert_eq!(
        q.init_sliced_find_path(refs[0], refs[0], &START, &START, &filter, 0)?,
        Status::OK
    );
    q.detach();
    nav.remove_tile(refs[2])?;
    slot.attach_streaming(&nav, 7)?.detach();
    nav.remove_tile(refs[0])?;
    reject_streaming(&mut slot, &nav, 7);
    Ok(())
}

#[test]
fn streaming_rechecks_each_interval_and_fails_on_lost_history() -> Result<(), Error> {
    let (mut nav, refs) = strip()?;
    let mut current = job(&nav, &refs, 1)?;
    let mut stale = job(&nav, &refs, 1)?;
    let mut extra = add_panel(&mut nav, 10)?;
    for _ in 0..=REMOVAL_LOG_CAPACITY {
        let data = nav.remove_tile(extra)?;
        extra = nav.add_tile(data)?;
        current.attach_streaming(&nav, 7)?.detach();
    }
    reject_streaming(&mut stale, &nav, 7);
    nav.remove_tile(refs[1])?;
    reject_streaming(&mut current, &nav, 7);
    Ok(())
}

#[test]
fn streaming_distinguishes_restoring_an_unrelated_tile_from_editing_state() -> Result<(), Error> {
    let (mut nav, refs) = strip()?;
    let extra = add_panel(&mut nav, 10)?;
    let mut initial = vec![0; nav.tile_state_size(extra)?];
    nav.store_tile_state(extra, &mut initial)?;
    nav.set_poly_area(extra, 5)?;
    let mut slot = job(&nav, &refs, 1)?;
    let unloaded = nav.unload_tile(extra)?;
    let prepared = prepare_tile(nav.params(), Limits::UNLIMITED, unloaded.bytes)?;
    assert_eq!(nav.commit_with_state(prepared, &unloaded.state)?, extra);
    assert_eq!(nav.poly_area(extra)?, 5);
    slot.attach_streaming(&nav, 7)?.detach();
    nav.restore_tile_state(extra, &initial)?;
    assert_eq!(nav.poly_area(extra)?, 0);
    add_panel(&mut nav, 11)?;
    reject_streaming(&mut slot, &nav, 7);
    Ok(())
}

#[test]
fn streaming_cannot_rebind_after_owner_drop_or_switch_modes_implicitly() -> Result<(), Error> {
    let (nav, refs) = strip()?;
    let mut slot = job(&nav, &refs, 1)?;
    assert!(matches!(slot.attach(&nav, 7), Err(Error::MeshChanged)));
    drop(nav);
    let (mut other, same_refs) = strip()?;
    assert_eq!(refs, same_refs);
    reject_streaming(&mut slot, &other, 7);
    add_panel(&mut other, 11)?;
    reject_streaming(&mut slot, &other, 7);
    slot.reset();
    let mut q = slot.attach_streaming(&other, 7)?;
    assert!(matches!(
        q.update_sliced_find_path(1, &DefaultFilter::default()),
        Err(Error::InvalidParameter(_))
    ));
    assert_eq!(q.max_nodes(), 16);
    Ok(())
}

#[test]
fn streaming_refuses_structural_changes_with_global_resolution() -> Result<(), Error> {
    let (mut nav, refs) = strip()?;
    nav.set_global_off_mesh_links(true);
    let mut slot = job(&nav, &refs, 1)?;
    slot.attach_streaming(&nav, 7)?.detach();
    add_panel(&mut nav, 11)?;
    reject_streaming(&mut slot, &nav, 7);
    Ok(())
}

#[test]
fn streaming_refuses_off_mesh_endpoints_frontier_and_parent_chain() -> Result<(), Error> {
    let (mut nav, refs) = strip()?;
    nav.remove_tile(refs[0])?;
    let start = island::add_island(&mut nav)?;
    let link = start | 1;
    assert!(nav.off_mesh_connection_by_ref(link).is_some());
    let filter = DefaultFilter::default();
    for (goal, steps) in [(link, 0), (refs[3], 1), (refs[3], 8)] {
        let mut slot = DetachedQuery::new(&nav, 16)?;
        let mut q = slot.attach_streaming(&nav, 7)?;
        q.init_sliced_find_path(start, goal, &START, &END, &filter, 0)?;
        let (status, _) = q.update_sliced_find_path(steps, &filter)?;
        if steps == 8 {
            assert_eq!(status, Status::OK);
            assert!(q.is_in_closed_list(link));
            assert!(q.is_in_closed_list(goal));
        }
        q.detach();
        slot.attach_streaming(&nav, 7)?.detach();
        let spare = add_panel(&mut nav, 11)?;
        reject_streaming(&mut slot, &nav, 7);
        nav.remove_tile(spare)?;
    }
    Ok(())
}
