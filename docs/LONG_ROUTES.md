# Long-route measurement

For a single path in 0.2.6, see [sliced A*](../README.md#one-sliced-search).
For routing through sector summaries, see [directed routes](#directed-routes).
The unreleased [`detour::PathScheduler`](../README.md#sharing-a-frame-budget-across-paths)
shares work across independent jobs, including path reconstruction. Its
[frame workload](../examples/path_frames.rs) measures that scheduler separately.

## Streaming bursts and corridor repair

Run [streaming_routes](../examples/streaming_routes.rs) from this checkout
with the unreleased `detour` scheduler.

```sh
cargo run --locked --release -p navmesh-rs --no-default-features --features std,detour --example streaming_routes
```

A 64 by 48 grid has four walls with narrow openings and one square per
loaded tile. The initial and edited trials submit 128 trips between opposite edges plus three
control jobs. Each slot has 4,096 nodes. After one turn per job the program
cancels two controls and reloads a discovered tile of the third. Its result
must be `Error::MeshChanged`. Four unrelated reloads follow on the same
frames in every trial. Each frame after the first allows 2,048 turns.

Compare `initial_fair` (one turn per job) with `initial_batched` (up to 2,048
consecutive turns). The program then unloads one central tile, runs both
full searches again and offers the original corridors to `submit_repair`
using the longer quantum. Compare `edited_hint_batched` with
`edited_full_batched` to isolate the effect of repair. Only full routes count
towards latency. Plain scheduling must preserve every corridor and status.
All trials check endpoints, current filter decisions and forward portals.

On one x86-64 Linux release run with the features above, the first full
route arrived earlier when jobs could keep the scheduler for 2,048 turns.
For each mesh state the two full searches performed exactly the same
work and returned identical paths.

| Trial | First full frame | Median frame | p95 frame | Last frame | Turns | A* expansions |
|---|---:|---:|---:|---:|---:|---:|
| Initial, one turn | 53 | 77 | 95 | 95 | 191,007 | 177,668 |
| Initial, up to 2,048 | 2 | 57 | 94 | 95 | 191,007 | 177,668 |
| Edited, one turn | 52 | 78 | 95 | 96 | 192,873 | 179,472 |
| Edited, up to 2,048 | 2 | 58 | 95 | 96 | 192,873 | 179,472 |
| Edited, up to 2,048 with hints | 2 | 7 | 10 | 11 | 18,937 | 2,114 |

The removed tile affected 61 routes. The scheduler revalidated 67 intact
corridors, repaired 60 and retried one full search. The 18,937 turns included
13,338 hint checks, 63 repair steps, 3,421 emitted references and one
stale failure. Of 128 outputs, 69 matched fresh A* exactly. Hints used
13,456 references versus 13,400 for fresh searches, with at most two
extra references on any route.

The first frame counts toward latency. Frame numbers represent simulated
work allowances. Each trial times one burst of submissions and individual
`advance` calls. Hint copying, sorting and storage growth count toward
submission. Scheduler creation, resolving endpoints, tile edits, consuming
paths and validation are excluded. Timings vary with load and cache state.
The trials run in fixed order. The p99 for a small number of frames can
equal the maximum. Polygon counts describe corridor size. Distance and
traversal cost can differ even for equal counts.

## Guided searches and owned hints

The [same workload](../examples/streaming_routes.rs) also runs a fresh
search using a shared `RouteGuide`. It builds eight distance fields from
the corners and edge midpoints on the current resident graph. For a node
in tile A and a goal in B each field L contributes
`max(0, hops(L,B) - hops(L,A))`. Unknown distances contribute zero.
The maximum estimate times a configured step distance competes with the
straight-line estimate. The search uses the larger value, with the
uniform cost multiplier. Tile links carry direction. The guide ignores
connectivity inside a tile, filter restrictions and varying portal spacing.
The estimate can overstate travel distance, so compare actual output costs
before adopting it. A large step distance puts more weight on tile crossings.

### Choosing a path policy

- Use `submit` for ordinary sliced A*, especially after opening a cheaper
  path or changing costs. Increase the filter revision when filter behavior
  changes. Re-resolve references after tile edits.
- Try `submit_guided` when many new requests can share the setup and your
  filter reports `uniform_cost`. It never removes neighbors from the graph.
  New jobs ignore foreign or structurally outdated guides. Active jobs
  retain the hint across unrelated edits, subject to normal streaming
  checks. Rebuild when `guide.is_current(&nav)` becomes false. An
  unsuccessful or node-limited attempt retries the ordinary search from
  scratch, so hard failures may take longer. `guided_expansions` is a
  subset of `expansions`. `guide_resets` counts the retry setup turns.
- Use `submit_repair` for continuity when an intact old route is still
  acceptable. `submit_repair_owned` takes the same arguments with a final
  `Vec<PolyRef>` in place of a slice. The vector's spare capacity also
  stays in the slot until removal. Budget `ceil(2 * len / 8)` preparation
  turns before validation. Each turn adds or drains up to eight entries
  in an index heap, at most 16 levels per entry. A failed operation
  consumes one turn. Repeated references fail through `result`. Call
  `reserve_owned_repairs` before the burst to preallocate the extra
  indexes. Query reset, allocation beyond the reservation and acquiring
  the original vector remain outside `advance`.

### Comparing the workloads

`initial_guided` and `edited_guided` use the same 2,048-turn quantum as
their ordinary batched controls. The mixed trials reuse the edited world,
assigning every third job a short local trip, the next a common destination
on the opposite edge and the last its original endpoint. Output groups
report completed-job expansions and waits by side, distance and shared
destination. All runs check the live route. Owned repairs must match the
borrowed results exactly, including whether the old hint needs a bridge.

`setup_us` includes guide construction or owned index reservation. The
owned run moves the existing vector from the earlier successful search.
There is no copy before submission. `scratch_bytes` is the scheduler's
reserved vector storage immediately after submission, including any
owned hints. The guide table is shown separately. `guide_tile_visits`
counts setup work outside the turn budget. A table row needs 36 bytes
per resident tile, plus one temporary queue index per tile during setup.

`corridor_cost` evaluates a corridor using the current filter and directed
portal midpoints, including endpoint segments. It gives the same positions
for identical output paths even when search histories differ. This is a
comparison against fresh A*, with no claim of global optimality.
`ratio_p95` and `ratio_max` compare candidate and baseline costs per trip.
The [scheduler tests](../tests/path_scheduler.rs) also show how an intact
detour can remain traversable when reopening a gate or lowering an area
cost makes the direct path cheaper.

### Observed guide and preparation tradeoffs

One x86-64 Linux release run with the command above used 32-bit references,
a step distance of one world unit and 128 measured requests per trial. All
requests returned complete routes. The two cancellations and one deliberate
stale request are additional controls. Counts include their work. All
latencies in the table are simulated frames. Wall times below come from a
single run and can vary with CPU load.

| Trial | Quantum | First | Median | p95 | p99 | Last | Turns | A* expansions |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Fresh ordinary | 2,048 | 2 | 57 | 94 | 95 | 95 | 191,007 | 177,668 |
| Fresh guided | 2,048 | 2 | 10 | 17 | 18 | 18 | 34,439 | 21,096 |
| Edited ordinary | 2,048 | 2 | 58 | 95 | 95 | 96 | 192,873 | 179,472 |
| Edited guided | 2,048 | 2 | 9 | 16 | 17 | 17 | 31,663 | 18,262 |
| Edited borrowed hint | 2,048 | 2 | 7 | 10 | 11 | 11 | 18,937 | 2,114 |
| Edited owned hint | 2,048 | 2 | 7 | 12 | 12 | 12 | 22,315 | 2,114 |
| Mixed ordinary | 1 | 2 | 53 | 82 | 82 | 82 | 165,602 | 156,215 |
| Mixed guided | 1 | 2 | 11 | 13 | 13 | 13 | 23,645 | 14,258 |
| Mixed guided | 2,048 | 2 | 7 | 12 | 13 | 13 | 23,645 | 14,258 |

In the mixed workload all 43 short trips finished on frame 2 with fair
rotation. Batching guided jobs delayed some short trips until frame 13.
Keep fair rotation when late short trips would disrupt the application.

| Policy | Total ordinary cost | Total candidate cost | Trips costing more | Worst increase |
|---|---:|---:|---:|---:|
| Fresh guided | 11,531.725 | 10,452.608 | 4 | 0.37% |
| Edited guided | 11,560.629 | 10,473.410 | 5 | 0.38% |
| Edited repair, both modes | 11,560.629 | 11,580.603 | 28 | 1.09% |
| Mixed guided, both quanta | 8,404.511 | 7,401.939 | 1 | 0.37% |

These are measured differences in portal-midpoint cost. A route counts
as more expensive when it exceeds the fresh cost by more than 0.0001.
This one grid cannot bound cost differences on other maps.

The initial table used 104,868 bytes, visited 23,232 tiles across eight
fields and took 0.66 ms to build. Scheduler storage was 31,765,404 bytes
before hint buffers. For fresh batched paths, total submission plus
advancement fell from 56.20 to 8.64 ms with the guide. The p95 advance
time fell from 0.69 to 0.58 ms. On the edited world p95 advance time
increased from 0.65 to 0.78 ms despite finishing the burst sooner.

Owned repair reduced submission from 0.51 to 0.04 ms after a separate
0.29 ms reservation. It moved 3,378 turns into frame budgets and used
32,035,168 bytes of scheduler storage including the moved vectors.
Submission plus advancement cost 3.22 ms versus 3.03 ms for borrowed
hints. Choose ownership for predictable preparation, with a possible
increase in total work.

## Measuring the eight-slot queue

The ignored `route_world` integration test measures sliced searches through
`crowd::PathQueue`. Enable `parallel` and run the ignored test in release mode. The module documentation
lists the environment controls and JSON report destination.

Both worlds use seeded terrain, a spanning wall, an elevated slab and directed
off-mesh links. The dense variant adds seeded boxes with null-area roofs: 6 metre
blocks, 176 occupied blocks per 256, independent edge lengths of 1.2 to 3.6 metres,
and a 14 metre top. Density must average 300 to 1000 polygons per nonempty tile.
Every report includes the parameters, tile counts and density distribution.
Fixture reuse checks the configuration, generator source and every tile digest.

Each cohort defaults to 1000 reproducible endpoint pairs. Reference and production
execution alternate order per pair. Calibration uses thread CPU per actual sliced
expansion. The 1 millisecond frame contains four units targeting 0.25 milliseconds
each; the effective iteration count is printed and can be pinned across worlds.
Frames are simulated iteration budgets, while measured unit and frame CPU report
all overruns. Calibration does not guarantee a hard time limit. Queue calls include
initialization and finalization, whose work is not bounded by expansion count.

The baseline publishes its first corridor when the queue returns a result, including
a usable partial corridor after pool exhaustion. Pool exhaustion and completion are
reported separately. The concurrent cohort submits 64 requests at frame one, holds
eight in the queue and retains the remainder in a caller backlog. It collects every
finished result after each unit, before expiration. This measures existing FIFO
service, including caller waiting; it does not establish a fair scheduling policy.

A valid query can return a partial corridor for a disconnected goal. This is
distinct from an API error. Reachability is resolved by reaching a connected goal
or exhausting the search without exhausting the pool for an unreachable goal.
Pool exhaustion remains unresolved and fails the reachability agreement bar.

The independent quality reference is unbounded A* over directed incoming portals.
It uses portal midpoint distance and area costs, with separate labels for different
entries to a polygon. It is a quality oracle, not the production comparator. Its
CPU and expansion counts are not interchangeable with a reference that keeps only
one label per polygon.

Direction agreement charges the delivered first 50 metres, then an exact completion
from that point. A shorter corridor counts only if it reaches the goal. Missing
prefixes cannot earn agreement credit. A separate greedy baseline finalizes the best
node after one frame of sliced search. Both report coverage and agreement counts.
Acceptance bars are reported even when they fail; successful test execution means
the measurement completed, not that the planner met those bars.

Use `NAV_ROUTE_QUALITY_ONLY=1` with the original `NAV_ROUTE_FRAME_UNITS` to replay
correctness checks across worker threads without repeating a CPU baseline.
Each pair owns its query state; indexed collection preserves digest order.
This mode reports quality and deterministic concurrent frame counts, omitting
CPU statistics. A regression compares complete reports from one and four workers.
Reuse matching saved timing cohorts when only these correctness metrics change.

Sector compression, streaming, hierarchy memory and edit fan-out require a sector
planner and are outside this flat baseline. Existing corpus parity and determinism
checks remain independent compatibility gates.

## Directed routes

Enable the optional `route` feature and build a `SectorGraph::from_mesh` after
installing the complete world, applying modifiers and linking its connections.
The builder contracts reciprocal polygon links into sector regions and records
the remaining directed arcs. It resolves both ends of every crossing against
the installed polygon links, including runtime links and distant landings.

Sector and super-sector records use version 3. Regenerate both from the source
tiles when upgrading; older versions are rejected with
`InvalidSnapshot(WrongVersion)`. A sector record includes sorted directed arcs,
run-length polygon membership and, when stitched, outgoing region addresses. A
stitched super-sector records directed local arcs and exits addressed by
destination sector and region. Every stitched exit also carries the 64-bit
content id of the destination sector's summary (a fingerprint of its source
tiles), and a super-sector record lists the content id of each of its sectors.
Decoding rejects a record whose exits name two content ids for one sector.
Records from different bakes are detected where they are combined: a graph
marks a super-sector stale while its record and resident summaries disagree on
a summary version, while a crossing inside it names another content id, and
while one of its exits lands in a sector whose own super-sector record lists
another content id. `RouteIndex::build` rejects stale records, and
`RouteIndex::build_exact` also rejects such exits and requires stitched records
with resolved destinations. A partial re-bake therefore ends with fresh records
once every summary of the new bake that names a changed sector is inserted, in
any order.

Individually collected tile batches produce isolated (unstitched) sector
summaries. Their connectivity is estimated, not exact: facing portals join where
their runs overlap in both directions, and an off-mesh link joins the first
region whose box holds its far end within a millimetre (only across the 3 x 3
neighbouring super-sectors). An index built from them is a hint that can report
connections that do not exist and miss ones that do. Only records stitched by
`SectorGraph::from_mesh` against a complete installed world are exact; bind
isolated summaries that way before certifying a route.

Inserting and decoding records charge their work against the graph's
`Limits::max_work` (one unit per examined region, portal pair, off-mesh landing
test, exit and cost-table cell), so a crafted record ends in `LimitExceeded`
with the graph unchanged instead of an unbounded rebuild.

Prepare a `RouteAtlas` with the same mesh and filter, then create a `Navigator`.
Submit two `WindowPoint` endpoints with `request`. Call `update` repeatedly
with one shared frame budget and the maximum units per scheduler turn. An
unanswered request gets priority over a continuation. The directed region
search checks reachability. A short live search in the reciprocal start region
can publish a prefix toward a coarse crossing. Keep calling `update` while
the agent walks. The prefix and its endpoint stay available until acknowledged,
and the continuation starts at that endpoint.

Level-two search considers several concrete crossing positions on a wide
border. Live refinement spans multiple sectors and a one-sector margin. It
prices each step between incoming and outgoing portal midpoints using the
current polygon's area cost. If the node limit is reached, the scheduler
shortens the window and can fall back to single-sector refinement. A
single-sector window starts with a small node pool and, when that runs out,
retries with the whole pool before the request fails. `Navigator::new`
rejects a pool smaller than the passable polygon count of the atlas's largest
sector, so that retry always fits.

On `RouteState::Segment`, `segment` gives the polygon corridor, `corners` gives
its string-pulled steering points and `toward` gives the endpoint to acknowledge
with `advance`. The last acknowledgment sets `Complete`. Call `cancel` to release the request.

If a window or its margin needs a missing sector, the navigator reports
`Waiting` for that sector after the caller acknowledges the available segment.
It uses the same window after reload. Call `sync` after residency changes. It compares slot identities
outside the frame budget, restarts active windows and wakes waiting requests.
A request whose published segment crosses an unloaded tile fails alone with
`MeshChanged`. A changed tile generation, modifier revision or runtime-link
edit returns `MeshChanged` from `sync` or `update` and fails every request, so
no getter returns a corridor through the edit. Rebuild the graph and atlas and
resubmit from the current position. The current navigator retains the level-two payloads while level-one
tiles stream. Its mesh binding, scheduler handles and live polygon corridors
are process-local.

Live refinement allocates node and hash-table pages as it examines links. A
window reuses these pages when the next search starts. A work unit can include
corridor finalization. Work done outside the expansion loop (a window's node
pool, finalization, string pulling of a published segment, tile scans after
streaming) is charged too: what the current unit cannot pay becomes a debt the
request pays before its next step. The work
budget alone gives no wall-clock guarantee. The ignored `route_world` harness
selects the candidate with `NAV_ROUTE_CANDIDATE=1` and the `parallel,route`
features. Quality replay and pinned timing use the same seeded pair order.
