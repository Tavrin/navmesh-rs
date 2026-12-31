//! Deterministic fixtures shared by the example and the regression tests.
use navmesh_rs::bake::{BakeConfig, Input};

pub struct Ground {
    pub verts: Vec<f32>,
    pub tris: Vec<i32>,
    pub config: BakeConfig,
}

impl Ground {
    pub fn input(&self) -> Input<'_> {
        Input::new(&self.verts, &self.tris)
    }

    pub fn new(cells: i32, subdivisions: i32, rough: bool) -> Self {
        let mut config = BakeConfig::default();
        let c = &mut config.recast;
        c.tile_size = cells;
        c.cs = 0.25;
        c.ch = 1.0 / 32.0;
        c.walkable_climb = 8;
        c.walkable_height = 32;
        c.walkable_radius = 1;
        c.max_edge_len = 0;
        c.min_region_area = 4;
        c.detail_sample_dist = 0.5;
        c.detail_sample_max_error = 0.04;
        let mut verts = Vec::new();
        let mut tris = Vec::new();
        let stride = subdivisions + 1;
        let spacing = cells as f32 * c.cs / subdivisions as f32;
        for z in 0..=subdivisions {
            for x in 0..=subdivisions {
                let height = if rough {
                    ((x * 3 + z * 5 + x * z * 7) % 9) as f32 / 32.0
                } else {
                    0.0
                };
                verts.extend_from_slice(&[x as f32 * spacing, height, z as f32 * spacing]);
                if x < subdivisions && z < subdivisions {
                    let i = z * stride + x;
                    tris.extend_from_slice(&[
                        i,
                        i + stride,
                        i + stride + 1,
                        i,
                        i + stride + 1,
                        i + 1,
                    ]);
                }
            }
        }
        Self {
            verts,
            tris,
            config,
        }
    }
}
