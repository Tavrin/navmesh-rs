//! cargo run -p navmesh-rs --example detached_jobs --no-default-features --features std,detour
#[cfg(feature = "detour")]
mod hall;

#[cfg(feature = "detour")]
fn main() -> Result<(), navmesh_rs::Error> {
    use hall::{END, START};
    use navmesh_rs::detour::{DefaultFilter, DetachedQuery, Status};
    use navmesh_rs::{Budget, Error};
    use std::time::Instant;

    let (mut nav, start) = hall::build()?;
    let (gate, end) = (start + 1, start + 3);
    let filter = DefaultFilter::default();
    let revision = 0; // Fixed filter rules throughout this example.
    let mut point = DetachedQuery::new(&nav, 16)?;
    let mut nearby = DetachedQuery::new(&nav, 16)?;
    let mut path = Vec::with_capacity(16);

    for round in 0..2 {
        point
            .attach(&nav, revision)?
            .init_sliced_find_path(start, end, &START, &END, &filter, 0)?;
        let mut circle = nearby
            .attach(&nav, revision)?
            .begin_polys_around_circle(start, &START, 4., 16)?;

        // One expansion per job in each frame. The mesh remains editable
        // between frames, including immediately after each explicit detach.
        loop {
            let mut query = point.attach(&nav, revision)?;
            let (status, _) = query.update_sliced_find_path(1, &filter)?;
            query.detach();
            let mut query = nearby.attach(&nav, revision)?;
            circle.resume(&mut query, &filter, &mut Budget::new(1))?;
            query.detach();

            if round == 0 {
                nav.set_poly_flags(gate, 0)?;
                assert!(matches!(
                    point.attach(&nav, revision),
                    Err(Error::MeshChanged)
                ));
                assert!(matches!(
                    nearby.attach(&nav, revision),
                    Err(Error::MeshChanged)
                ));
                break;
            }
            if !status.is_in_progress() && circle.is_done() {
                // Finalization is outside the expansion allowance.
                let mut query = point.attach(&nav, revision)?;
                let begin = Instant::now();
                let result = query.finalize_sliced_find_path(&filter, &mut path, 16)?;
                let elapsed = begin.elapsed();
                assert_eq!(result, Status::OK);
                assert_eq!(path, [start, gate, start + 2, end]);
                assert_eq!(circle.results().len(), 4);
                println!(
                    "Path {path:?}, {} nearby polygons, finalization {elapsed:?}",
                    circle.results().len()
                );
                break;
            }
        }
        // Cancel or retire both jobs and reuse the workspaces and output buffer.
        drop(circle);
        point.reset();
        nearby.reset();
        nav.set_poly_flags(gate, 1)?;
    }
    Ok(())
}

#[cfg(not(feature = "detour"))]
fn main() {
    eprintln!("Enable the detour feature to run this example.");
}
