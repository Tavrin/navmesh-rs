use navmesh_rs::Error;
use navmesh_rs::detour::{NavMesh, NavMeshCreateParams, PolyRef, create_nav_mesh_data};

pub fn add_island(nav: &mut NavMesh) -> Result<PolyRef, Error> {
    // The only way out of this island is a baked off-mesh connection
    // landing on the second ground tile.
    nav.add_tile(create_nav_mesh_data(&NavMeshCreateParams {
        verts: &[0, 0, 0, 0, 0, 1, 1, 0, 1, 1, 0, 0],
        vert_count: 4,
        polys: &[0, 1, 2, 3, u16::MAX, u16::MAX, u16::MAX, u16::MAX],
        poly_flags: &[1],
        poly_areas: &[0],
        poly_count: 1,
        nvp: 4,
        off_mesh_con_verts: &[0.5, 0., 0.5, 1.5, 0., 0.5],
        off_mesh_con_rad: &[0.2],
        off_mesh_con_flags: &[1],
        off_mesh_con_areas: &[0],
        off_mesh_con_dir: &[0],
        off_mesh_con_count: 1,
        bmax: [1., 1., 1.],
        cs: 1.,
        ch: 1.,
        walkable_climb: 0.5,
        walkable_height: 2.,
        ..Default::default()
    })?)
}
