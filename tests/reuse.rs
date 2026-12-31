#![cfg(feature = "recast")]

#[cfg(feature = "detour")]
use navmesh_rs::CancelToken;
use navmesh_rs::recast::{BuildScratch, CompactHeightfield, Heightfield, PolyMesh, PolyMeshDetail};
use navmesh_rs::{Error, Limits, UpstreamFixes, Workspace};

#[cfg(feature = "detour")]
#[path = "../examples/terrain/mod.rs"]
mod terrain;

#[test]
fn recycled_clone_does_not_repeat_the_original_span_allocations() {
    let mut scratch = BuildScratch::new(1024);
    let mut ws = Workspace::new();
    let mut original =
        Heightfield::new_with_scratch(&mut ws, 4, 1, [0.; 3], [4.; 3], 1., 1., &mut scratch)
            .unwrap();
    let before = scratch.stats();
    for x in 0..3 {
        original.add_span(&mut ws, x, 0, 0, 1, 63, 0).unwrap();
    }
    let copy = original.clone();
    let mut extended = original.clone();
    original.recycle(&mut scratch);
    let first = scratch.stats();
    assert!(first.allocations > before.allocations);
    assert!(first.requested_bytes > before.requested_bytes);
    copy.recycle(&mut scratch);
    assert_eq!(scratch.stats(), first);

    // Cloning a three-span field can drop spare capacity. Growth of that
    // clone must still be charged and included exactly once on recycle.
    extended.add_span(&mut ws, 3, 0, 0, 1, 63, 0).unwrap();
    let grew = usize::from(ws.usage().bytes > 0);
    extended.recycle(&mut scratch);
    assert_eq!(scratch.stats().allocations - first.allocations, grew);
    assert_eq!(
        scratch.stats().requested_bytes - first.requested_bytes,
        2 * ws.usage().bytes
    );
}

#[test]
fn recycled_fields_clear_all_columns_and_charge_cold_sizes() {
    let mut scratch = BuildScratch::new(1 << 20);
    let mut ws = Workspace::new();
    for size in [11, 3, 11] {
        let mut hf = Heightfield::new_with_scratch(
            &mut ws,
            size,
            size,
            [0.; 3],
            [12.; 3],
            1.,
            1.,
            &mut scratch,
        )
        .unwrap();
        assert_eq!(ws.usage().bytes, size as usize * size as usize * 4);
        assert_eq!(hf.walkable_span_count(), 0);
        for x in 0..size {
            hf.add_span(&mut ws, x, 0, 0, 1, 63, 0).unwrap();
            if x == 0 {
                assert_eq!(
                    ws.usage().bytes,
                    core::mem::size_of::<navmesh_rs::recast::Span>()
                );
            }
        }
        let mut field =
            CompactHeightfield::build_with_scratch(&mut ws, 2, 1, &hf, &mut scratch).unwrap();
        let usage = ws.usage();
        let fresh = CompactHeightfield::build(&mut ws, 2, 1, &hf).unwrap();
        assert_eq!(usage, ws.usage());
        assert_eq!(field.cells, fresh.cells);
        assert_eq!(field.spans, fresh.spans);
        assert_eq!(field.areas, fresh.areas);
        // Caller-visible data may have been edited arbitrarily.
        field.cells[0].index = u32::MAX;
        field.spans[0].reg = 42;
        field.areas[0] = 0;
        field.recycle(&mut scratch);
        hf.recycle(&mut scratch);
    }
    let mut hf =
        Heightfield::new_with_scratch(&mut ws, 3, 3, [0.; 3], [3.; 3], 1., 1., &mut scratch)
            .unwrap();
    ws.set_limits(Limits {
        max_bytes: 0,
        ..Limits::default()
    });
    assert_eq!(
        hf.add_span(&mut ws, 0, 0, 0, 1, 63, 0),
        Err(Error::LimitExceeded)
    );
    assert_eq!(hf.walkable_span_count(), 0);
}

#[test]
fn detail_cache_matches_ordered_faces_and_float_bits_after_refinements() {
    let mut ws = Workspace::new();
    let mut hf = Heightfield::new(&mut ws, 16, 16, [0.; 3], [16.; 3], 1., 0.125).unwrap();
    for x in 0..16 {
        for z in 0..16 {
            hf.add_span(&mut ws, x, z, 0, 1, 63, 0).unwrap();
        }
    }
    let mut field = CompactHeightfield::build(&mut ws, 4, 8, &hf).unwrap();
    let mesh = PolyMesh {
        nvp: 4,
        nverts: 4,
        npolys: 1,
        maxpolys: 1,
        cs: 1.,
        ch: 0.125,
        verts: vec![0, 1, 0, 0, 1, 15, 15, 1, 15, 15, 1, 0],
        polys: vec![0, 1, 2, 3, 65535, 65535, 65535, 65535],
        regs: vec![1],
        ..PolyMesh::default()
    };
    let mut scratch = BuildScratch::new(4096);
    for (phase, spacing) in [0.625, 1.0, 1.3, 1.8, 2.25].into_iter().enumerate() {
        for (i, span) in field.spans.iter_mut().enumerate() {
            let (x, z) = (i % 16, i / 16);
            span.reg = 1;
            span.y = if (1..15).contains(&x) && (1..15).contains(&z) {
                1 + ((3 * x + 7 * z + x * z + phase) % 6) as u16
            } else {
                1
            };
        }
        let cold = PolyMeshDetail::build(&mut ws, &mesh, &field, spacing, 0.05).unwrap();
        let usage = ws.usage();
        assert!(cold.verts.len() > 4 * 3);
        let warm = PolyMeshDetail::build_with_scratch(
            &mut ws,
            &mesh,
            &field,
            spacing,
            0.05,
            UpstreamFixes::NONE,
            &mut scratch,
        )
        .unwrap();
        assert_eq!(usage, ws.usage());
        assert_eq!(cold.meshes, warm.meshes);
        assert_eq!(cold.tris, warm.tris);
        assert!(
            cold.verts
                .iter()
                .map(|x| x.to_bits())
                .eq(warm.verts.iter().map(|x| x.to_bits()))
        );
        assert!(scratch.retained_bytes() <= scratch.max_retained_bytes());
    }
}

#[cfg(feature = "detour")]
#[test]
fn bytes_survive_alternating_tiles_empty_input_and_parallel_groups() {
    use navmesh_rs::bake::{self, LinkExtraction, Partition};
    use terrain::Ground;

    let mut ws = Workspace::new();
    let mut workers = [
        BuildScratch::new(512 << 10),
        BuildScratch::new(1024),
        BuildScratch::new(0),
    ];
    let small = Ground::new(24, 1, false);
    let mut large = Ground::new(48, 16, true);
    large.config.recast.tile_size = 24;
    large.config.links = Some(LinkExtraction {
        drop: None,
        climb: None,
        jump: None,
        spacing_cells: 2,
        area_ids: [1; 3],
        flags: [1; 3],
    });
    let blocked = vec![0; large.tris.len() / 3];
    for (g, cache, empty, partition) in [
        (&large, true, false, Partition::Watershed),
        (&small, false, false, Partition::Layers),
        (&large, true, true, Partition::Monotone),
        (&small, true, false, Partition::Watershed),
        (&large, true, false, Partition::Monotone),
    ] {
        let mut input = g.input();
        if empty {
            input.areas = Some(&blocked);
        }
        let mut config = g.config;
        config.partition = partition;
        let expected = bake::tiles(&input, &config, &mut ws).unwrap();
        assert_eq!(expected.tiles.iter().all(|t| t.data.is_none()), empty);
        for s in &mut workers {
            s.set_detail_cache(cache);
        }
        let serial = bake::tiles_with_scratch(&input, &config, &mut ws, &mut workers[0]).unwrap();
        assert_eq!(serial.tiles, expected.tiles);
        let parallel =
            bake::tiles_parallel_with_scratch(&input, &config, &mut ws, &mut workers).unwrap();
        assert_eq!(parallel.tiles, expected.tiles);
        for s in &workers {
            assert!(s.retained_bytes() <= s.max_retained_bytes());
            assert!(s.stats().peak_retained_bytes <= s.max_retained_bytes());
        }
    }
    assert!(workers[0].retained_bytes() > 0);
    workers[0].release();
    assert_eq!(workers[0].retained_bytes(), 0);
}

#[cfg(feature = "detour")]
#[test]
fn warm_storage_obeys_memory_work_and_cancellation_and_can_retry() {
    use navmesh_rs::bake::{tiles, tiles_parallel_with_scratch, tiles_with_scratch};
    use terrain::Ground;

    let g = Ground::new(32, 1, false);
    let input = g.input();
    let mut ws = Workspace::new();
    let mut scratch = BuildScratch::new(512 << 10);
    let expected = tiles(&input, &g.config, &mut ws).unwrap();
    for _ in 0..2 {
        let before = scratch.stats();
        assert_eq!(
            tiles_with_scratch(&input, &g.config, &mut ws, &mut scratch)
                .unwrap()
                .tiles,
            expected.tiles
        );
        if before.allocations > 0 {
            assert_eq!(before.allocations, scratch.stats().allocations);
        }
    }
    assert!(scratch.stats().allocations > 0);
    for (bytes, work) in [(0, u64::MAX), (12000, u64::MAX), (usize::MAX, 1)] {
        let mut c = g.config;
        c.tile_limits.max_bytes = bytes;
        c.tile_limits.max_work = work;
        let cold = tiles(&input, &c, &mut ws).unwrap_err();
        let warm = tiles_with_scratch(&input, &c, &mut ws, &mut scratch).unwrap_err();
        assert_eq!(warm, cold);
    }
    let mut c = g.config;
    c.tile_limits.max_bytes = 1 << 20;
    c.max_total_bytes = 3 << 20;
    let mut workers = [scratch, BuildScratch::new(4 << 20)];
    let error = tiles_parallel_with_scratch(&input, &c, &mut ws, &mut workers).unwrap_err();
    assert_eq!(error.tile, None);
    assert_eq!(error.error, Error::LimitExceeded);
    let token = CancelToken::new();
    token.cancel();
    ws.set_cancel_token(Some(token));
    assert_eq!(
        tiles_with_scratch(&input, &c, &mut ws, &mut workers[0])
            .unwrap_err()
            .error,
        Error::Cancelled
    );
    ws.set_cancel_token(None);
    assert_eq!(
        tiles_with_scratch(&input, &c, &mut ws, &mut workers[0])
            .unwrap()
            .tiles,
        expected.tiles
    );
}
