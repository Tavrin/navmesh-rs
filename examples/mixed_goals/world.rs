//! One common destination mix and set of world changes for both examples.
use super::district::{cell, new_mesh, reload};
use navmesh_rs::Error;
use navmesh_rs::detour::{DefaultFilter, NavMesh, PolyRef};

const WIDTH: usize = 32;
const HEIGHT: usize = 24;
pub const JOBS: usize = 4 * HEIGHT;
// At most four neighbors per square, with no off-mesh links.
pub const MAX_LINKS: usize = 4 * WIDTH * HEIGHT;
pub const ROUTE_TURNS: u64 = 1024;
pub struct World {
    pub mesh: NavMesh,
    pub filter: DefaultFilter,
    pub goals: [(PolyRef, [f32; 3]); 3],
    pub starts: Vec<(PolyRef, [f32; 3])>,
    pub revision: u64,
}

pub fn percentile(sorted: &[u128], pct: usize) -> u128 {
    sorted[(sorted.len() * pct).div_ceil(100) - 1]
}

pub fn stages(mut visit: impl FnMut(&World) -> Result<(), Error>) -> Result<(), Error> {
    let mut mesh = new_mesh(1024)?;
    let mut grid = [[0; WIDTH]; HEIGHT];
    let mut starts = Vec::with_capacity(JOBS);
    for (z, row) in grid.iter_mut().enumerate() {
        for (x, r) in row.iter_mut().enumerate() {
            if x == 12 && z != 4 {
                continue;
            }
            *r = cell(&mut mesh, x as i32, z as i32)?;
            if z == 16 && (14..=29).contains(&x) {
                mesh.set_poly_area(*r, 1)?;
            }
            if x < 4 {
                starts.push((*r, [x as f32 + 0.5, 0., z as f32 + 0.5]));
            }
        }
    }
    let goals = [4, 12, 20].map(|z| (grid[z][31], [31.5, 0., z as f32 + 0.5]));
    let mut w = World {
        mesh,
        filter: DefaultFilter::default(),
        goals,
        starts,
        revision: 0,
    };
    w.filter.area_cost[1] = 3.;
    for stage in ["closed", "streamed_gate", "price_cut", "unchanged_reload"] {
        match stage {
            "streamed_gate" => {
                cell(&mut w.mesh, 12, 16)?;
            }
            "price_cut" => w.filter.area_cost[1] = 0.5,
            "unchanged_reload" => reload(&mut w.mesh, grid[0][31])?,
            _ => {}
        }
        w.revision += 1;
        println!(
            "stage={stage} jobs={JOBS} goals={} route_turns={ROUTE_TURNS}",
            w.goals.len()
        );
        visit(&w)?;
    }
    Ok(())
}
