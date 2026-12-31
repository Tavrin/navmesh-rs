//! Four adjacent squares in one Detour tile. The second polygon is a gate.
use navmesh_rs::Error;
use navmesh_rs::detour::{
    NavMesh, NavMeshCreateParams, NavMeshParams, PolyRef, create_nav_mesh_data_with_spare_links,
};

pub const START: [f32; 3] = [0.5, 0., 0.5];
pub const END: [f32; 3] = [3.5, 0., 0.5];

pub fn tile(flags: u16) -> Result<Vec<u8>, Error> {
    let edge = u16::MAX;
    let verts: Vec<u16> = (0..=4).flat_map(|x| [x, 0, 0, x, 0, 1]).collect();
    #[rustfmt::skip]
    let polys = [
        0, 1, 3, 2, edge, edge,    1, edge,
        2, 3, 5, 4,    0, edge,    2, edge,
        4, 5, 7, 6,    1, edge,    3, edge,
        6, 7, 9, 8,    2, edge, edge, edge,
    ];
    create_nav_mesh_data_with_spare_links(
        &NavMeshCreateParams {
            verts: &verts,
            vert_count: 10,
            polys: &polys,
            poly_count: 4,
            nvp: 4,
            poly_flags: &[flags; 4],
            poly_areas: &[0; 4],
            bmax: [4., 1., 1.],
            cs: 1.,
            ch: 1.,
            walkable_climb: 0.5,
            build_bv_tree: true,
            ..Default::default()
        },
        2,
    )
}

pub fn build() -> Result<(NavMesh, PolyRef), Error> {
    let mut nav = NavMesh::new(&NavMeshParams {
        orig: [0.; 3],
        tile_width: 4.,
        tile_height: 1.,
        max_tiles: 4,
        max_polys: 16,
    })?;
    let first = nav.add_tile(tile(1)?)?;
    Ok((nav, first))
}
