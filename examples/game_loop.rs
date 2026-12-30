//! Two agents share a frame budget. Close a gate while one agent is moving.
//! cargo run -p navmesh-rs --no-default-features --features std,detour --example game_loop
#[cfg(feature = "detour")]
mod district;

#[cfg(feature = "detour")]
fn main() -> Result<(), navmesh_rs::Error> {
    use district::{cell, new_mesh, reload};
    use navmesh_rs::detour::{DefaultFilter, PathScheduler, Status};
    use navmesh_rs::{Budget, Error};

    let mut nav = new_mesh(16)?;
    let mut street = [0; 6];
    for (x, r) in street.iter_mut().enumerate() {
        *r = cell(&mut nav, x as i32, 0)?;
    }
    for x in 2..=4 {
        cell(&mut nav, x, 1)?; // detour around the gate at x = 3
    }
    let distant = cell(&mut nav, 20, 0)?;
    let filter = DefaultFilter::default();
    let mut paths = PathScheduler::new(&nav, 2, 16)?;
    paths.set_quantum(16)?;
    let from = [0.5, 0., 0.5];
    let goal = [5.5, 0., 0.5];
    let first = paths.submit(&nav, street[0], street[5], &from, &goal, &filter, 0)?;
    let second = paths.submit(&nav, street[0], street[5], &from, &goal, &filter, 0)?;

    let mut gate_closed = false;
    let mut finished = 0;
    for tick in 1..=40 {
        if tick == 2 {
            reload(&mut nav, distant)?;
        }
        let step = paths.advance(&nav, &filter, 0, &mut Budget::new(3));
        println!(
            "tick {tick} used {} turns, repaired {}",
            step.turns, step.repaired
        );
        while let Some(id) = paths.next_ready() {
            let corridor = match paths.result(&nav, 0, &id) {
                Ok(Some(p)) if p.status == Status::OK => p.path.to_vec(),
                Err(Error::MeshChanged) => {
                    // Discard the stale job. Only the gate changed, so the
                    // second agent and goal still occupy their original cells.
                    assert_eq!(id, second);
                    paths.remove(&id)?;
                    paths.submit(&nav, street[0], street[5], &from, &goal, &filter, 0)?;
                    continue;
                }
                Err(e) => return Err(e),
                _ => return Err(Error::Failed), // game policy requires full paths
            };
            paths.remove(&id)?;
            if id == first {
                assert_eq!(corridor, street);
                // The first agent reached x = 1. Stop following the old route
                // when the gate closes and offer only the remaining corridor.
                nav.set_poly_flags(street[3], 0)?;
                gate_closed = true;
                paths.submit_repair(
                    &nav,
                    street[1],
                    street[5],
                    &[1.5, 0., 0.5],
                    &goal,
                    &filter,
                    0,
                    &corridor[1..],
                )?;
            } else {
                assert!(gate_closed && !corridor.contains(&street[3]));
                println!("agent can move along {} polygons", corridor.len());
                finished += 1;
            }
        }
        if finished == 2 {
            return Ok(());
        }
    }
    Err(Error::Failed)
}

#[cfg(not(feature = "detour"))]
fn main() {
    eprintln!("This example requires the detour feature.");
}
