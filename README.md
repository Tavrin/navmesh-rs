# navmesh-rs

Build walkable navigation meshes from triangles, find paths through streamed
tiles and steer crowds around moving obstacles. `navmesh-rs` brings Recast,
Detour, DetourCrowd and DetourTileCache from
[recastnavigation](https://github.com/recastnavigation/recastnavigation) to pure Rust.

| Task | Start with | Cargo features | Availability |
|---|---|---|---|
| [Bake triangles into tiles](#tiled-baking) | `bake::tiles`, `BakedTiles::into_navmesh` | `recast`, `detour` | 0.2.6 |
| [Find a path and turn it into waypoints](#usage) | `detour::NavMeshQuery`, `find_path`, `find_straight_path` | `detour` | 0.2.6 |
| [Spread A* over frames](#one-sliced-search) | `NavMeshQuery::init_sliced_find_path` | `detour` | 0.2.6 |
| [Stream tiles and check references](#streaming-tiles) | `detour::prepare_tile`, `NavMesh::commit`, `ref_state` | `detour` | 0.2.6 |
| [Move agents](#crowd) | `crowd::Crowd` | `crowd` | 0.2.6 |
| [Carve obstacles](#dynamic-obstacles) or [toggle gates](docs/DYNAMIC-MODIFIERS.md) | `tilecache::TileCache` or `dynamic::DynamicLayer` | `tilecache` or `dynamic` | 0.2.6 |
| [Edit tiles between search steps](#path-jobs-across-frames-unreleased) | `detour::DetachedQuery` | `detour` | Unreleased |
| [Share a frame budget across paths](#sharing-a-frame-budget-across-paths) | `detour::PathScheduler` | `detour` | Unreleased |
| [Guide many fresh paths through a tiled world](#guiding-fresh-paths) | `detour::RouteGuide`, `PathScheduler::submit_guided` | `detour` | Unreleased |
| [Route a group across weighted terrain](#sharing-a-destination) | `detour::GoalGuide`, `GoalGuideBuilder`, `PathScheduler::submit_to_goal` | `detour` | Unreleased |
| [Route while a guide builds](#routing-before-a-guide-is-ready) | `PathScheduler::submit_to_goal_slot`, `boost_urgent`, `advance_with_goals` | `detour` | Unreleased |
| [Get earlier routes or replan after an edit](#replanning-after-an-edit) | `PathScheduler::set_quantum`, `submit_repair` | `detour` | Unreleased |
| [Reuse buffers for rebakes](#repeated-tile-builds-unreleased) | `recast::BuildScratch`, `bake::tiles_with_scratch` | `recast`, `detour` | Unreleased |

[0.2.6 API reference](https://docs.rs/navmesh-rs/0.2.6/navmesh_rs/) ·
[Cargo features](#features) · [Task index for coding agents](llms.txt)

## Install

```toml
[dependencies]
navmesh-rs = "0.2.6"
```

Import `navmesh_rs` in Rust 1.88 or later. Default features include baking,
queries, crowds, obstacle carving and 64-bit polygon references.

**Unreleased APIs require this checkout.** For a local consumer, use a Cargo
path dependency pointing at the directory containing this crate's `Cargo.toml`.
Run the example commands below from the repository root.

Upgrading from 0.1? Update the version requirement and construct `RaycastHit`
with `RaycastHit::default()`. The struct gained an `edge` field and is now
non-exhaustive. Restart a resumable search if it returns `Error::MeshChanged`.
See the [0.2 migration notes](CHANGELOG.md#020---2026-11-04).

## Usage

For a single tile, follow the Recast stages below. If you already have Detour
tile bytes, start at `NavMesh::new_single`. For a tiled world, see
[tiled baking](#tiled-baking) or [tile streaming](#streaming-tiles).

```rust
use navmesh_rs::detour::{self, DefaultFilter, NavMesh, NavMeshCreateParams, NavMeshQuery};
use navmesh_rs::recast::{self, CompactHeightfield, ContourSet, Heightfield, PolyMesh, PolyMeshDetail};
use navmesh_rs::{Error, Workspace};

fn build_and_query(verts: &[f32], tris: &[i32]) -> Result<(), Error> {
    // Generation: one call per upstream stage (upstream demo settings).
    let mut ws = Workspace::new();
    let (bmin, bmax) = recast::calc_bounds(verts);
    let (w, h) = recast::calc_grid_size(&bmin, &bmax, 0.3);
    let mut hf = Heightfield::new(&mut ws, w, h, bmin, bmax, 0.3, 0.2)?;
    let mut areas = vec![0u8; tris.len() / 3];
    recast::mark_walkable_triangles(&mut ws, 45.0, verts, tris, &mut areas)?;
    hf.rasterize_triangles(&mut ws, verts, tris, &areas, 4)?;
    let mut chf = CompactHeightfield::build(&mut ws, 10, 4, &hf)?;
    recast::erode_walkable_area(&mut ws, 2, &mut chf)?;
    recast::build_distance_field(&mut ws, &mut chf)?;
    recast::build_regions(&mut ws, &mut chf, 0, 8, 20)?;
    let cset = ContourSet::build(&mut ws, &chf, 1.3, 40, recast::CONTOUR_TESS_WALL_EDGES)?;
    let pmesh = PolyMesh::build(&mut ws, &cset, 6)?;
    let dmesh = PolyMeshDetail::build(&mut ws, &pmesh, &chf, 1.8, 0.2)?;

    // Tile bytes in upstream's DNAV layout, loaded into a single-tile navmesh.
    let flags = vec![1u16; pmesh.npolys as usize];
    let tile = detour::create_nav_mesh_data(&NavMeshCreateParams {
        verts: &pmesh.verts,
        vert_count: pmesh.nverts,
        polys: &pmesh.polys,
        poly_flags: &flags,
        poly_areas: &pmesh.areas,
        poly_count: pmesh.npolys,
        nvp: pmesh.nvp,
        detail_meshes: &dmesh.meshes,
        detail_verts: &dmesh.verts,
        detail_verts_count: (dmesh.verts.len() / 3) as i32,
        detail_tris: &dmesh.tris,
        detail_tri_count: (dmesh.tris.len() / 4) as i32,
        bmin: pmesh.bmin,
        bmax: pmesh.bmax,
        walkable_height: 2.0,
        walkable_radius: 0.6,
        walkable_climb: 0.9,
        cs: 0.3,
        ch: 0.2,
        build_bv_tree: true,
        ..Default::default()
    })?;
    let (nav, _) = NavMesh::new_single(tile)?;

    // Queries.
    let mut query = NavMeshQuery::new(&nav, 2048)?;
    let filter = DefaultFilter::default();
    let ext = [2.0, 4.0, 2.0];
    let (a, pa, _) = query.find_nearest_poly(&[1.0, 0.0, 1.0], &ext, &filter)?;
    let (b, pb, _) = query.find_nearest_poly(&[9.0, 0.0, 9.0], &ext, &filter)?;
    let mut path = Vec::new();
    query.find_path(a, b, &pa, &pb, &filter, &mut path, 256)?;
    let mut corners = Vec::new();
    query.find_straight_path(&pa, &pb, &path, &mut corners, 64, 0)?;
    Ok(())
}
```

For a live agent, check both refs returned by `find_nearest_poly`. A zero
ref means the search box held no matching polygon. `find_path` returns
a corridor of polygon references. Pass that corridor to `find_straight_path`
for points an agent can follow. Check the returned `Status` for
`PARTIAL_RESULT`, `OUT_OF_NODES` and `BUFFER_TOO_SMALL` before using it.

### One sliced search

In 0.2.6, keep a `NavMeshQuery` borrowing the same mesh throughout the job.

1. Call `init_sliced_find_path` with the resolved endpoints and filter.
2. While `status.is_in_progress()`, call `update_sliced_find_path(max_iter, &filter)`
   each frame. It returns the new status and the expansion count.
3. Call `finalize_sliced_find_path` once after completion. Allow separate time
   for corridor reconstruction. Inspect the final status even on success.

For a mesh that changes between frames, see
[detached jobs](#path-jobs-across-frames-unreleased).

## Streaming tiles

In 0.2.6, create a tiled mesh with `detour::NavMesh::new` and `NavMeshParams`.
Install bytes directly with `add_tile` or split the work across threads.

1. Prepare bytes on a worker with `detour::prepare_tile` using the mesh
   parameters and `Limits`. Use `prepare_tile_with_layout` for a custom ref layout.
2. Install a prepared tile with `NavMesh::commit`. To cap installation work,
   use `commit_budgeted` and retry the returned tile on `Committed::Refused`.
3. Use `unload_tile` to reserve a tile's references while it is away. Prepare
   the original bytes and pass the saved state to `commit_with_state` to
   restore runtime flags and areas. `remove_tile` retires the references.

`NavMesh::ref_state` distinguishes valid, unloaded, stale and invalid refs.
Use `mark_known` to declare the expected layer count per column. `Status::UNLOADED_BORDER` on a
partial path means a search reached a known unloaded border. Load the
needed tiles and retry before deciding the goal is unreachable. See
[diagnostic reports](docs/REPORTS.md) for identifying the missing columns.

## Path jobs across frames (unreleased)

The [detached jobs example](examples/detached_jobs.rs) interleaves a sliced A*
path and a polygon radius search, closes a gate between frames, cancels both
jobs and reuses their workspaces. Run it from the checkout with Detour
and the standard library enabled.

```sh
cargo run --locked -p navmesh-rs --example detached_jobs --no-default-features --features std,detour
```

1. Create a `detour::DetachedQuery::new(&nav, max_nodes)?` per path. Use
   `storage.attach(&nav, filter_revision)?` for each step. The guard exposes
   `NavMeshQuery` and returns the workspace on drop or `detach()`. Keep a
   `PolysAroundSearch` token separately for radius results.
2. Use revision zero for a fixed filter. Give every change to filter decisions
   or costs a fresh revision, including tile edits that affect a custom filter.
   With `attach`, switching meshes, editing the mesh or changing the revision
   returns `Error::MeshChanged`. Discard the old token, call `storage.reset()`,
   resolve the endpoints again and restart.
3. Budget expansions with `update_sliced_find_path` or `Budget` for the
   radius token. While the status is in progress or the token reports
   `Progress::Exhausted`, schedule another frame. Finalize a completed path
   separately. Inspect `PARTIAL_RESULT`, `OUT_OF_NODES`, `BUFFER_TOO_SMALL`
   and `UNLOADED_BORDER` before using it. A partial corridor alone cannot
   establish that a goal is unreachable.

### Choosing a policy for streaming worlds

Keep `attach` when you need the route to reflect the latest tile set.
For a standard sliced A* job that may finish on the older route, call
`storage.attach_streaming(&nav, filter_revision)?` at **every** step,
including initialization and finalization. Use zero path options. Call
`reset()` before switching policies or lending an idle workspace to a new job.

A ground-only job can survive unrelated tile arrivals and removals. It can
miss a better route opened by a new tile. Restart if removal history expires
or a tile containing an endpoint or a discovered polygon is removed, even
if the same tile is immediately reloaded. Runtime
link edits, changed flags or areas and changed border declarations also
invalidate it. With global off-mesh resolution or any off-mesh polygon in
the search, restart after a tile edit. Radius and any-angle searches retain
strict revision checks.

### Sharing a frame budget across paths

Create `detour::PathScheduler::new(&nav, slots, max_nodes)?` once per filter
policy. Slots preallocate queries, corridors and touched tile indexes. Memory
scales with `slots * max_nodes`.

1. Call `submit(&nav, start, end, &from, &to, &filter, revision)` with resolved
   endpoints. Keep the handle to cancel or poll the job. A full scheduler
   returns `Error::LimitExceeded`.
2. Give `advance(&nav, &filter, revision, &mut budget)` the frame's remaining
   `Budget`. By default jobs rotate after each turn across frames. An ordinary
   turn covers one expansion, one partial path border check, one polygon
   written to the corridor or a failed job.
3. Read `next_ready()` in completion order or poll `result(&nav, revision, &handle)`
   directly. A pending job returns `Ok(None)`. A ready corridor borrows the
   slot and is checked against the current mesh and revision.
4. Call `remove(&handle)` after using the result, on failure or to cancel.
   On `Error::MeshChanged`, resolve fresh endpoints before resubmitting.

The streaming rules above apply. A partial path requires an unchanged
structural epoch from the start of finalization through retrieval so border
checks refer to the same mesh.
Work per turn varies with link and layer counts, filters, open list updates
and recent removals. Measure frame time with your own inputs.

Run the [frame workload](examples/path_frames.rs) from this checkout.

```sh
cargo run --locked --release -p navmesh-rs --no-default-features --features std,detour --example path_frames
```

The example sends six bursts of 48 jobs through a tiled district. Each burst
starts with 192 turns before the same cancellations and tile edits. Compare
192, 768 and 3,072 turns per subsequent frame to see the tradeoff between
frame cost and route latency. Each budget runs with a static mesh and with
unrelated reloads every fourth frame plus one touched tile reload per burst.
Both scenarios cancel two jobs per burst. The example checks each successful
corridor and status against ordinary sliced A*. It prints work counts and
p50, p95, p99 and maximum values for `advance` time, burst submission time
and frames to success. Budget endpoint selection, submission (including
node table resets), tile edits and result handling separately.

### Guiding fresh paths

For many trips on a resident mesh, build a shared table of tile distances.
Choose up to eight distinct landmarks near opposite ends of common trips.
Give `step` in world units, for example the smaller tile dimension.
Build the table outside the frame loop and reuse it across submissions.

```rust
use navmesh_rs::detour::{
    DefaultFilter, NavMesh, PathHandle, PathScheduler, PolyRef, RouteGuide, TileRef,
};
use navmesh_rs::Error;
use std::sync::Arc;

fn build_guide(
    nav: &NavMesh, landmarks: &[TileRef], step: f32,
) -> Result<Arc<RouteGuide>, Error> {
    Ok(Arc::new(RouteGuide::new(nav, landmarks, step)?))
}

fn submit_trip(
    nav: &NavMesh, paths: &mut PathScheduler, guide: &Arc<RouteGuide>,
    start: PolyRef, end: PolyRef, from: [f32; 3], to: [f32; 3],
) -> Result<PathHandle, Error> {
    let filter = DefaultFilter::default();
    paths.submit_guided(nav, start, end, &from, &to, &filter, 0, guide)
}
```

The guide prioritizes tiles using the distances from each landmark.
It can reduce expansions on long trips with walls. It can also change the
route and its cost. Stale tables and filters without a uniform cost use
ordinary A*. A failed or node-limited guided search retries ordinary A*
within the same turn budget. Compare `paths.expansions(&h)?` and
`NavMeshQuery::corridor_cost` with a fresh `submit` on your own mesh.
[See how to choose a policy](docs/LONG_ROUTES.md#guided-searches-and-owned-hints).

### Sharing a destination

Route a group to the same point through road, mud and other areas with
different traversal costs. Build `detour::GoalGuide` once for the destination
and your `DefaultFilter`, then share it across starting positions. Each
direct route takes one scheduler turn per output polygon.

```rust
use navmesh_rs::detour::{DefaultFilter, GoalGuide, NavMesh, PathHandle, PathScheduler, PolyRef};
use navmesh_rs::Error;
use std::sync::Arc;

fn prepare(
    nav: &NavMesh, goal: PolyRef, to: [f32; 3], filter: &DefaultFilter,
) -> Result<Arc<GoalGuide>, Error> {
    Ok(Arc::new(GoalGuide::new(nav, goal, &to, filter)?))
}

fn send_one(
    nav: &NavMesh, jobs: &mut PathScheduler, filter: &DefaultFilter, revision: u64,
    start: PolyRef, from: [f32; 3], goal: PolyRef, to: [f32; 3], guide: &Arc<GoalGuide>,
) -> Result<PathHandle, Error> {
    jobs.submit_to_goal(nav, start, goal, &from, &to, filter, revision, guide)
}
```

Advance with the same filter and revision. After a gate opens or prices
change, call `guide.refresh(&nav, &filter)?` to reuse unchanged route
segments and find shortcuts. Resubmit with the new snapshot and update
the revision for filter changes. Run the [shared destination example](examples/shared_goal.rs)
to compare preparation time, p95 and p99 completion, and route costs.
See [how the guide handles edits](docs/LONG_ROUTES.md#shared-destination-and-weighted-terrain).

```sh
cargo run --locked --release -p navmesh-rs --no-default-features --features std,detour --example shared_goal -- --html routes.html
```

Open the new `routes.html` offline to switch between all three scenarios
and inspect individual trips. Omit `-- --html routes.html` for text output.

To [prepare several destinations across frames](docs/LONG_ROUTES.md#preparing-several-destinations-across-frames),
start a `detour::GoalGuideBuilder` with `new` or `refresh`. Give each
`advance` a work budget, then call `finish` on completion. The
[mixed destination example](examples/mixed_goals.rs) measures the slowest
preparation step and checks 96 routes after tile and road price changes.

```sh
cargo run --locked --release -p navmesh-rs --no-default-features --features std,detour --example mixed_goals -- 1024
```

### Routing before a guide is ready

For a burst of time-sensitive paths, [start the searches immediately](docs/LONG_ROUTES.md#routing-while-guides-build).
A cold request starts ordinary sliced A*. If its destination guide
becomes ready during the search, the job can switch to that guide.
For a late arrival, `boost_urgent` alternates its turns with ordinary turns
under the same budget.

```rust
use navmesh_rs::detour::{DefaultFilter, GoalGuideBuilder, NavMesh, PathScheduler, PolyRef};
use navmesh_rs::{Budget, Error};

fn route(
    nav: &NavMesh, start: PolyRef, from: [f32; 3], end: PolyRef, to: [f32; 3],
    filter: &DefaultFilter, max_links: usize,
) -> Result<(), Error> {
    let mut paths = PathScheduler::new(nav, 32, 1024)?;
    paths.reserve_goal_slots(1)?;
    paths.prepare_goal(0, GoalGuideBuilder::new(nav, end, &to, filter, max_links)?)?;
    let request = paths.submit_to_goal_slot(nav, start, end, &from, &to, filter, 0, 0)?;

    // Optional when other jobs are already queued. A busy boost leaves
    // this request in the normal rotation.
    let _accepted = paths.boost_urgent(&request, 256)?;

    // Each loop iteration simulates one frame.
    while paths.pending() != 0 || paths.pending_goals() != 0 {
        let mut turns = Budget::new(1024);
        let mut preparation = Budget::new(4096);
        paths.advance_with_goals(nav, filter, 0, &mut turns, &mut preparation);
        while let Some(handle) = paths.next_ready() {
            if let Some(result) = paths.result(nav, 0, &handle)? {
                println!("{:?} via {} polygons", result.status, result.path.len());
            }
            paths.remove(&handle)?;
        }
    }
    let _table = paths.prepared_goal(0)?;
    Ok(())
}
```

The [background example](examples/background_goals.rs) compares ordinary,
warm and cold starts, including the first arrival, p95 and p99 completion,
route costs and CPU time per frame.

```sh
cargo run --locked --release -p navmesh-rs --no-default-features --features std,detour --example background_goals
```


### Replanning after an edit

For an earlier first route in a burst, try `paths.set_quantum(256)?`. A job
can spend that many consecutive turns before rotating, even across frames.
The frame budget still applies. Larger values can delay short jobs behind
long ones. Use `set_quantum(1)` to restore the default.

The [game loop](examples/game_loop.rs) closes a gate while two agents
share three turns per tick. One has moved and the other has a stale job.

```sh
cargo run --locked -p navmesh-rs --no-default-features --features std,detour --example game_loop
cargo run --locked --release -p navmesh-rs --no-default-features --features std,detour --example streaming_routes
```

Keep a copy of the last full corridor before removing its job. After a
change, stop following the old path and resolve the current and goal
polygons. For distinct endpoints matching the remaining corridor, call
`submit_repair(&nav, current, goal, &from, &to, &filter, revision, remaining)`.
The slice must include both endpoints, contain no repeated references and
fit in `max_nodes`. Use `submit` for a new goal or a fresh cost comparison.

Each validation turn checks one polygon and its incoming portal. A valid
ground corridor can finish without an expansion. Otherwise the scheduler
searches across the damaged interval and keeps the surviving prefix and
suffix. It retries
a full search on off-mesh hints, failed joins, overlap or insufficient
space. A blocked ground endpoint returns `Error::InvalidRef`. Handle
`Error::MeshChanged` and partial results as for ordinary jobs.

To spread preparation across frames, call
`paths.reserve_owned_repairs(longest_hint)?` once while idle. Then pass an
owned `Vec<PolyRef>` as the final argument to `submit_repair_owned`. The
scheduler copies and indexes the hint incrementally during `advance`.
`PathFrame::preparation_steps` counts these turns, and a duplicate
polygon fails through `result`. Use the borrowed `submit_repair` if
you need the original vector or an immediate duplicate error.

A repaired route may miss a shortcut or cost more than a fresh search.
A failed repair adds work before retrying. Borrowed submission copies the hint and
sorts its indices outside `advance`. Extra storage per slot grows with its
longest hint. `PathFrame` reports `hint_checks` and `repair_steps` alongside
ordinary work, plus `revalidated`, `repaired` and `fallbacks`. A repair step
can initialize a search, reject a join or retire up to 32 old nodes. See the
[128-route comparison](docs/LONG_ROUTES.md#streaming-bursts-and-corridor-repair)
for the workload and how to interpret the results.

## Tiled baking

With `recast` and `detour`, use `bake::tiles` for serial builds. Enable
`parallel` to run `bake::tiles_parallel` on Rayon workers.

```toml
navmesh-rs = { version = "0.2.6", features = ["parallel"] }
```

```rust
use navmesh_rs::{bake::{self, BakeConfig, Input}, Limits, Workspace};

let verts = [0., 0., 0., 0., 0., 24., 24., 0., 24., 24., 0., 0.];
let tris = [0, 1, 2, 0, 2, 3];
let input = Input::new(&verts, &tris);
let mut config = BakeConfig::default();
config.recast.tile_size = 32; // cells; other Recast settings are also in cell units
config.tile_limits.max_bytes = 64 << 20;
config.max_total_bytes = 2 << 30; // setup + retained tiles + concurrent workspaces
config.tile_limits.max_work = 100_000_000;
let mut setup = Workspace::new(); // optionally limit validation/bucketing separately
let baked = bake::tiles_parallel(&input, &config, &mut setup)?;
let nav = baked.into_navmesh(Limits::default())?;
# Ok::<(), bake::BakeError>(())
```

`tiles_parallel` uses the current Rayon pool when `parallel` is enabled
and the serial implementation otherwise. Choose a custom pool to set the
worker count. Both functions preserve triangle order and return row-major
tiles, including empty tiles. Insertion into the navmesh stays serial. Errors identify the first
failing tile in that order. Input supports per-triangle areas, convex area volumes
and off-mesh connections. Limits apply independently and cumulatively per tile.
Setup has its own workspace budget. Retained output and concurrent tiles add to
memory use, and Rayon's scheduler allocations are outside these budgets.
Leave `parallel` off for wasm and `no_std` builds.

### Repeated tile builds (unreleased)

Keep one `recast::BuildScratch` per worker when rebaking changing geometry.
A serial worker can reuse its buffers across calls.

```rust
use navmesh_rs::{Workspace, bake::{self, BakeConfig, Input}, recast::BuildScratch};
let mut scratch = BuildScratch::new(512 * 1024);
let mut setup = Workspace::new();
let config = BakeConfig::default();
let verts = [0., 0., 0., 0., 0., 8., 8., 0., 8., 8., 0., 0.];
let input = Input::new(&verts, &[0, 1, 2, 0, 2, 3]);
let first = bake::tiles_with_scratch(&input, &config, &mut setup, &mut scratch)?;
let next = bake::tiles_with_scratch(&input, &config, &mut setup, &mut scratch)?;
assert_eq!(first.tiles, next.tiles);
assert!(scratch.retained_bytes() <= 512 * 1024);
scratch.release();
# Ok::<(), bake::BakeError>(())
```

For parallel builds pass a mutable slice of workers to
`bake::tiles_parallel_with_scratch`. Workers process contiguous groups of
tiles. A finite `max_total_bytes` reserves all supplied scratch caps in
addition to the usual setup, output and active worker budgets. Warm builds
charge the same tile limits. All outputs remain independently owned.

For a custom pipeline, use `Heightfield::new_with_scratch`,
`CompactHeightfield::build_with_scratch` and
`PolyMeshDetail::build_with_scratch`. Call `field.recycle(&mut scratch)`
after the last use of each heightfield. Recycled vectors start empty.
An oversized allocation is dropped when it cannot fit the remaining cap.
Detail refinement caches work within a single polygon using about 14 KiB
of fixed-size arrays on the stack. Use `scratch.set_detail_cache(false)`
for tight stacks or to measure buffer reuse separately.

From a checkout, compare cold, detail-only, buffer-only and combined builds
on flat, rough, dense and alternating large/small tiles.

```sh
cargo run --locked --release -p navmesh-rs --example reuse
```

The example checks every tile against `bake::tiles`. It reports median
elapsed time per bake and totals after one warm-up round. Allocation
counts and requested bytes cover only the recyclable buffers. The retained
high-water mark includes warm-up. These fixtures measure a single worker.

### Incremental baking for large worlds

For large worlds, implement `bake::GeometrySource` to fetch the triangles in each
box in a fixed order. Drive a `bake::BakeJob` to bake one bordered column per
tile with the same pipeline as `tiles`.

Save a `BakeManifest` beside the tiles. After an edit,
`dirty_from_boxes(&config, &grid, &boxes)` names the tiles the edited boxes touch, the tiles
a larger grid added and, if the configuration or layout changed, every tile (`full_rebake`),
and `skip_unchanged` drops those whose input hash did not change. `retarget` moves the
manifest to the new grid and `apply` merges the job's `manifest_delta`, refusing a delta baked
under another configuration. Rebaking only the dirty tiles gives exactly the tiles and
manifest of a full bake.

`step` works in slices of a `Budget`, `run_parallel` uses the Rayon
pool, and a `CancelToken` stops a job without ever returning a partial tile. A navmesh fed
by `TileInstaller` keeps the newest queued version of each tile. `NavMesh::replace_tile`
preserves refs and runtime flags for identical bytes. A refused tile stays as it was.
After cancellation, `manifest_delta` lists the complete tiles that changed. For a large
`Input`, build a spatial index once with `Input::indexed`. Use the manifest only as a
cache for trusted content because its digests lack collision resistance.

```rust
use navmesh_rs::bake::{BakeConfig, BakeJob, GridLayout, Input, JobOptions};
use navmesh_rs::{Budget, Progress};

let verts = [0., 0., 0., 0., 0., 24., 24., 0., 24., 24., 0., 0.];
let tris = [0, 1, 2, 0, 2, 3];
let source = Input::new(&verts, &tris); // any `GeometrySource` works here
let config = BakeConfig::default();
let grid = GridLayout::from_input(&source, &config)?; // a world states its own bounds
let mut job = BakeJob::new(&source, &config, &grid, grid.keys(), JobOptions::default())?;
while job.step(&mut Budget::new(50_000))? != Progress::Done {
    while let Some(tile) = job.next_ready() { /* hand `tile.data` to the navmesh */ }
}
while let Some(tile) = job.next_ready() { /* the last tiles */ }
# Ok::<(), navmesh_rs::bake::BakeError>(())
```

## Crowd

The default `crowd` feature manages agents over an existing navmesh.
Resolve targets using `NavMeshQuery::find_nearest_poly`. Move requests
borrow the mesh to validate references. See [crowd replanning](docs/CROWD-REPLANNING.md)
for agent behavior after tile and gate edits. Agent speed must be strictly positive. Construct
non-exhaustive parameter structs with `Default::default()` (or an avoidance quality
preset), then assign individual fields.

```rust
use navmesh_rs::{Error, Workspace};
use navmesh_rs::crowd::{AgentParams, Crowd};
use navmesh_rs::detour::{DefaultFilter, NavMesh, NavMeshQuery};

fn simulate(nav: &NavMesh, start: [f32; 3], goal: [f32; 3]) -> Result<(), Error> {
    let mut ws = Workspace::new();
    let mut crowd = Crowd::new(&mut ws, nav, 64, 0.6)?;
    let agent = crowd.add_agent(&mut ws, nav, start, AgentParams::default())?;
    let query = NavMeshQuery::new(nav, 512)?;
    let (poly, target, _) = query.find_nearest_poly(&goal, &[2.0, 4.0, 2.0], &DefaultFilter::default())?;
    crowd.request_move_target(nav, agent, poly, target)?;
    for _ in 0..300 {
        crowd.update(&mut ws, nav, 1.0 / 30.0)?;
        let position = crowd.agent(agent).ok_or(Error::InvalidRef)?.npos;
        // Use position to drive the caller's presentation.
        let _ = position;
    }
    crowd.remove_agent(agent)?;
    Ok(())
}
```

`Crowd` provides target and velocity requests, target resets, sixteen query filters,
eight avoidance parameter slots, and read-only agent state. `PathCorridor`,
`LocalBoundary`, `ObstacleAvoidanceQuery`, `ProximityGrid`, and `PathQueue` can also
be used independently. Agent handles name reusable slots. The mesh is borrowed only
during calls, allowing tile changes between ticks. An update error may leave earlier
phases applied. Discard that tick's simulation result.

The opt-in `crowd-world` feature adds `crowd::world::CrowdWorld`. It supports
up to 2^24 agents behind generational handles, a world-wide sorted-cell neighbour
grid, steps charged per active agent to a `Budget` before they run, and `'DCRW'`
snapshots. `CrowdWorld::default_agent_params()` selects ORCA. Explicitly supplied
agent parameters are preserved. With `parallel`, its per-agent phases run on the current rayon pool and
give the same result for every thread count. Each agent follows the same trajectory as in
`Crowd` with `UpstreamFixes::NEAREST_NEIGHBOURS`, bit for bit.

For many agents with one destination, `crowd::field::GoalField` computes
path costs once over a region's polygons with Detour's cost model and steers
each agent through a short funnel.
Builds are budgeted and resumable. A tile change in the region starts a budgeted rebuild,
and earlier values are served as stale until it finishes. `GoalFieldCache` shares fields by
goal, filter and region under a byte cap.

### Optional reciprocal crowd avoidance

Set `AgentParams::avoidance` to `AvoidanceMode::Orca(OrcaParams::default())` to
select reciprocal half-plane velocity planning. `AgentParams::default()` selects the sampled
planner. `CrowdWorld::default_agent_params()` selects ORCA. See [ORCA parameters, geometry and limits](docs/ORCA.md) for the pure
planar API, budgets, qualification commands and collision-guarantee assumptions.

Review the [ORCA results](docs/ORCA-RESULTS.md) before integration. The current
candidate falls short of its oracle, penetration and cost acceptance criteria.

## Dynamic obstacles

The default `tilecache` feature adds `tilecache::TileCache`, validated `DTLR`
layer encoding/decoding, region/contour/polygon builders, cylinder/box/oriented-box
obstacles and incremental navmesh rebuilding. `RawCompressor` stores grids without
compression. Applications can implement `LayerCompressor` for other codecs.

```rust
use navmesh_rs::{Limits, Error};
use navmesh_rs::tilecache::{TileCache, TileCacheParams, RawCompressor,
    DefaultMeshProcess, ObstacleShape};
use navmesh_rs::detour::NavMesh;

fn carve(cache: &mut TileCache, nav: &mut NavMesh) -> Result<(), Error> {
    let obstacle = cache.add_obstacle(ObstacleShape::Cylinder {
        pos: [4.0, 0.0, 4.0], radius: 0.8, height: 2.0,
    })?;
    while !cache.update(1.0 / 30.0, nav)? {}
    cache.remove_obstacle(obstacle)?;
    while !cache.update(1.0 / 30.0, nav)? {}
    Ok(())
}
let params = TileCacheParams::new(32, 32, 0.3, 0.2, 128, 128);
let cache = TileCache::new(params, RawCompressor, DefaultMeshProcess, Limits::default())?;
// Add encoded layers, then build_nav_mesh_tiles_at before carving.
# Ok::<(), Error>(())
```

`MeshProcess` maps polygon areas/flags and optionally supplies off-mesh links.
Handles are salted. Stale references, full pools, more than eight touched layers,
malformed grids and exhausted work/byte limits return errors. Tile membership is
fixed while obstacle requests/rebuilds are pending. An update rebuilds at most one
layer. Errors preserve that pending rebuild for retry. Completed earlier rebuilds
remain applied. Custom codecs and hooks are responsible for their own internal
resource use. They write into the cache's budgeted output slices.

## Limits and runtime options

- Use `Limits` and `Workspace` to cap memory and work during baking. The tile
  reader validates section sizes, indices and references before use. Malformed
  data and exceeded limits return typed errors.
- Share a `Budget` across queries in one frame. Budgeted calls can return
  `Budgeted::Exhausted` with a partial result. Dijkstra-style searches and
  raycasts support resumption. See [work budgets](docs/VERIFICATION.md#work-budgets).
- Enable `NavMesh::set_global_off_mesh_links(true)` for links that can land
  in any loaded tile. The default checks the owner tile, its column and
  adjacent columns. Global links are rebuilt on tile changes. Endpoints snap
  to the nearest polygon within a search box sized by the link radius and
  the owner's walkable climb. The snapped point must lie within the horizontal
  radius. See [global off-mesh links](docs/VERIFICATION.md#global-off-mesh-links).
- For [ladders, steps and gaps](docs/BAKED-TRAVERSAL.md), configure extraction
  at bake time. Use [runtime links](docs/RUNTIME-LINKS.md) for connections
  that change after installation.

## Features

| Feature | Default | Purpose |
|---|---|---|
| `recast` | yes | navmesh generation |
| `detour` | yes | tile data, navmesh, queries |
| `dynamic` | no | [Gates and cost zones](docs/DYNAMIC-MODIFIERS.md) over baked polygons. Implies `detour`. |
| `route` | no | [Sector summaries and directed routes](docs/LONG_ROUTES.md#directed-routes). Implies `dynamic`. |
| `serde` | no | Serialize [diagnostic reports](docs/REPORTS.md). |
| `tilecache` | yes | Cached layers, dynamic obstacles and incremental rebuilds. Implies `recast` and `detour`. |
| `crowd` | yes | Agent simulation, corridors, avoidance and path queue. Implies `detour`. |
| `std` | yes | Floating-point functions from the platform libm |
| `libm` | no | Floating-point functions from the `libm` crate. Required without `std`. |
| `crowd-world` | no | `CrowdWorld` adds agent handles, a sorted-cell grid, budgeted steps and snapshots. Implies `crowd`. |
| `parallel` | no | Rayon tile workers and crowd-world phases |
| `polyref64` | yes | 64-bit polygon references. Disable for 32-bit tiles. |

For `no_std` targets with `alloc`, disable the defaults and select `libm`
along with the needed modules. To read tiles baked with default settings,
keep `polyref64` enabled. The reference width changes the tile byte format.

```toml
navmesh-rs = { version = "0.2.6", default-features = false, features = ["libm", "detour", "polyref64"] }
```

## Verification and compatibility

The [verification guide](docs/VERIFICATION.md) records comparisons against
the pinned C++ library on x86-64 Linux with glibc and default features.
The baseline matched 76,018 parity records, 9,200 tile-cache
records and 158,400 crowd simulation ticks. The guide also lists
[upstream API coverage](docs/VERIFICATION.md#upstream-api-coverage).

Default builds on other platforms can differ in the last bit at trigonometric
calls. With `libm` the recorded outputs matched across x86-64 Linux, AArch64
Linux and wasm32. See [cross-platform determinism](docs/VERIFICATION.md#cross-platform-determinism)
for the differences from the glibc build.

## Float imports, heuristic control and build diagnostics

`detour::create_nav_mesh_data_f32(&params, &world_vertices)` accepts existing
world-space polygon vertices. Set `vert_count`, polygon indices and adjacency,
flags, areas, bounds, and the other tile settings as for the quantized builder.
The float builder ignores `params.verts`. DNAV vertex coordinates preserve the supplied f32 bits.
Bounds must contain every vertex. Only the optional BV tree bounds use a grid.
Choose `cs` so the extent on every axis divided by `cs` fits 65,535, or disable
`build_bv_tree` for linear polygon scans. Import does not clip, weld, or infer
adjacency. The polygon/index limits of DNAV still apply.

`NavMeshQuery::find_path_with_heuristic_scale` takes the usual path arguments
followed by a finite, nonnegative scale. Use `0.0` for Dijkstra when a filter has
zero-cost links. For an admissible Euclidean heuristic, choose a scale no greater
than the minimum traversal cost per world-space distance. The ordinary
`find_path` keeps its upstream `0.999` scale. Path and nearest-polygon calls
accept both concrete filters and `dyn QueryFilter`. Concrete filters can be
specialized by the compiler. For batches, reuse the query, filter, corridor Vec
and straight-path Vec across calls so their storage is retained.

`PolyMesh::build_with_report(workspace, contours, nvp, strict)` returns the mesh
and a `TriangulationReport` counting incomplete contours and missing triangles.
With `strict = true`, incomplete clipping returns `Error::PartialTriangulation`.
The ordinary builder keeps upstream's partial-output behavior. The tile bake
exposes the report on each `Tile::triangulation`. Set
`BakeConfig::strict_triangulation` to reject partial output, with the tile location
carried by `BakeError`. Strict failures describe the first incomplete contour.

Choose the Rayon pool size for your terrain and hardware. See
[terrain and query measurements](docs/VERIFICATION.md#query-and-large-terrain-optimization-qualification)
for the tested workloads and comparison with C++.

## Licence

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or
[MIT license](LICENSE-MIT) at your option.

This crate is an altered, translated version of recastnavigation (Copyright (c) 2009 Mikko
Mononen and the recastnavigation contributors, zlib licence). It is not the original software.
The upstream licence is reproduced in [NOTICE](NOTICE).

Unless you explicitly state otherwise, any contribution intentionally submitted for inclusion in
this crate by you, as defined in the Apache-2.0 license, shall be dual licensed as above, without
any additional terms or conditions.
