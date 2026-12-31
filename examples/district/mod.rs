//! A streamable ground grid. One square polygon per tile keeps the fixture
//! independent of the Recast feature and leaves individual cells removable.
use navmesh_rs::detour::{
    NavMesh, NavMeshCreateParams, NavMeshParams, PolyRef, create_nav_mesh_data, prepare_tile,
};
use navmesh_rs::{Error, Limits};

pub fn new_mesh(max_tiles: i32) -> Result<NavMesh, Error> {
    NavMesh::new(&NavMeshParams {
        orig: [0.; 3],
        tile_width: 1.,
        tile_height: 1.,
        max_tiles,
        max_polys: 4,
    })
}

pub fn cell(nav: &mut NavMesh, x: i32, z: i32) -> Result<PolyRef, Error> {
    let (a, b) = (x as f32, z as f32);
    let bytes = create_nav_mesh_data(&NavMeshCreateParams {
        verts: &[0, 0, 0, 0, 0, 1, 1, 0, 1, 1, 0, 0],
        vert_count: 4,
        polys: &[0, 1, 2, 3, 0x8000, 0x8001, 0x8002, 0x8003],
        poly_flags: &[1],
        poly_areas: &[0],
        poly_count: 1,
        nvp: 4,
        tile_x: x,
        tile_y: z,
        bmin: [a, 0., b],
        bmax: [a + 1., 1., b + 1.],
        cs: 1.,
        ch: 1.,
        walkable_height: 2.,
        walkable_climb: 0.5,
        walkable_radius: 0.2,
        ..Default::default()
    })?;
    nav.add_tile(bytes)
}

pub fn reload(nav: &mut NavMesh, tile: PolyRef) -> Result<(), Error> {
    let old = nav.unload_tile(tile)?;
    let incoming = prepare_tile(nav.params(), Limits::UNLIMITED, old.bytes)?;
    let restored = nav.commit_with_state(incoming, &old.state)?;
    assert_eq!(tile, restored);
    Ok(())
}
