//! Run with cargo run --release -p navmesh-rs --example reuse.
//! Compare the same tile bytes under four combinations of cache and retention.
#[cfg(all(feature = "recast", feature = "detour"))]
mod terrain;

#[cfg(all(feature = "recast", feature = "detour"))]
fn main() -> Result<(), navmesh_rs::bake::BakeError> {
    use navmesh_rs::Workspace;
    use navmesh_rs::bake::{tiles, tiles_with_scratch};
    use navmesh_rs::recast::BuildScratch;
    use std::time::Instant;
    use terrain::Ground;

    let flat = Ground::new(32, 1, false);
    let rough = Ground::new(32, 16, true);
    let dense = Ground::new(32, 64, false);
    let large = Ground::new(64, 1, false);
    let mut setup = Workspace::new();
    const CAP: usize = 512 * 1024;
    const ROUNDS: usize = 9;
    println!(
        "case,mode,bakes,median_us_per_bake,buffer_allocs,requested_bytes,peak_retained_bytes,tile_bytes_per_round"
    );
    for (name, batch) in [
        ("flat", &[&flat][..]),
        ("rough", &[&rough][..]),
        ("dense", &[&dense][..]),
        ("alternating", &[&large, &flat][..]),
    ] {
        let expected = batch
            .iter()
            .map(|g| tiles(&g.input(), &g.config, &mut setup))
            .collect::<Result<Vec<_>, _>>()?;
        let bytes: usize = expected
            .iter()
            .flat_map(|b| &b.tiles)
            .filter_map(|t| t.data.as_ref())
            .map(Vec::len)
            .sum();
        assert!(bytes > 0);
        // Zero cap and disabled detail cache: count requests for exactly
        // the tracked buffers on the ordinary cold allocation schedule.
        let modes = [
            ("cold", 0, false),
            ("cache", 0, true),
            ("buffers", CAP, false),
            ("both", CAP, true),
        ];
        let mut workers = modes.map(|(_, cap, cache)| {
            let mut s = BuildScratch::new(cap);
            s.set_detail_cache(cache);
            s
        });
        let mut samples = [[0u128; ROUNDS]; 4];
        let mut warm = workers.each_ref().map(BuildScratch::stats);
        for round in 0..=ROUNDS {
            for offset in 0..modes.len() {
                let mode = (round + offset) % modes.len();
                let scratch = &mut workers[mode];
                let mut elapsed = 0;
                for (ground, reference) in batch.iter().zip(&expected) {
                    let start = Instant::now();
                    let output =
                        tiles_with_scratch(&ground.input(), &ground.config, &mut setup, scratch)?;
                    elapsed += start.elapsed().as_nanos();
                    assert_eq!(output.tiles, reference.tiles);
                    assert!(scratch.retained_bytes() <= scratch.max_retained_bytes());
                }
                if round == 0 {
                    warm[mode] = scratch.stats();
                } else {
                    samples[mode][round - 1] = elapsed;
                }
            }
        }
        for (i, (mode, _, _)) in modes.iter().enumerate() {
            samples[i].sort_unstable();
            let us = samples[i][ROUNDS / 2] as f64 / (1000. * batch.len() as f64);
            let stats = workers[i].stats();
            println!(
                "{name},{mode},{},{us:.2},{},{},{},{bytes}",
                ROUNDS * batch.len(),
                stats.allocations - warm[i].allocations,
                stats.requested_bytes - warm[i].requested_bytes,
                stats.peak_retained_bytes
            );
            workers[i].release();
            assert_eq!(workers[i].retained_bytes(), 0);
        }
    }
    Ok(())
}

#[cfg(not(all(feature = "recast", feature = "detour")))]
fn main() {
    eprintln!("This example requires the recast and detour features.");
}
