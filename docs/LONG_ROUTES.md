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

## Shared destination and weighted terrain

Use [`GoalGuide`](../src/detour/scheduler/goal.rs) for many starts moving
to the **same polygon and point** with different area prices. See the
[submission snippet](../README.md#sharing-a-destination) and
[runnable comparison](../examples/shared_goal.rs).

```sh
cargo run --locked --release -p navmesh-rs --no-default-features --features std,detour --example shared_goal -- --html routes.html
```

Choose a new file name on each run. Open the saved file in a browser to
compare the two paths for each start. Switch scenarios to see how a gate
or a price change moves the paths. The page embeds the Rust measurements
and portal positions. It needs no server or network connection.

### What the destination table stores

For each directed crossing from polygon A into B, store the price to
finish from its midpoint in B. A reverse Dijkstra search considers the
distance to each exit midpoint times B's area price, plus the price from
that exit onward. On first entry to the destination it uses the distance
to the goal point instead. It excludes immediate U-turns. Different
entries into the same polygon retain different labels. Lower total price
wins, then fewer crossings, then the lower sorted exit reference.

This optimizes the discrete portal model on the loaded mesh. It measures
segments at `f32` precision and sums them in `f64`. A forward
`corridor_cost` check uses `f32` accumulation and can round differently.
Steering and string pulling can change the distance. A path through
cheap terrain can revisit a polygon via a different entry. Supply only
simple corridors to the optional repair APIs.

### Admission, edits and fallback

- Both endpoints must pass the supplied `DefaultFilter`, including the
  landing checks for managed links. All area prices must be finite and
  strictly positive. Discounts below one are supported. Use ordinary
  scheduling for custom filters.
- Build once per destination and share an `Arc<GoalGuide>`. In addition to
  ordinary admission, `submit_to_goal` checks the filter and finds the
  start polygon's exits with one binary search plus a scan of its outgoing
  portals. It ranks the exits using the exact starting position. With a
  matching table and a complete route that fits, each turn writes one
  polygon. `PathFrame::goal_routes` counts direct completions.
- A mismatched mesh, price table or destination at submission falls back
  to ordinary sliced A*. A disconnected, single-polygon or over-capacity
  route does too. Inspect the result status as usual. The ordinary
  heuristic uses a fixed scale and can prefer a costlier route with
  discounts below one.
- Direct jobs require the same mesh snapshot through retrieval. Even an
  unrelated reload makes them stale. On `Error::MeshChanged`, remove
  the job, resolve the endpoints and resubmit. Keep using the same filter
  semantics and revision for each job and increment the revision whenever
  those semantics change.
- After an edit, `old.refresh(&nav, &filter)?` returns a new table for
  the same destination. It reuses a suffix only if every portal, midpoint
  and price along it matches. Changes can propagate into retained routes,
  so new shortcuts compete with intact old paths. Price-only changes
  reuse the directed geometry. Mesh or flag-mask changes rescan and sort
  the live links. If a replacement invalidates the goal reference, resolve
  the new goal and call `GoalGuide::new`.
- Refresh checks that retained route lengths match their updated successors.
  With widely different prices, rounding can hide a cheaper but longer
  suffix. If the lengths disagree, refresh recomputes the labels on the
  same portal list. In this case `reused()` returns zero and `expansions()`
  counts work from both passes.
- Prepare eager guides outside the frame loop. Allow for both tables
  during refresh. Suffix validation uses two temporary `usize` entries
  per old portal. Propagation uses at most three `usize` entries per
  new portal for the incoming index and heap. These phases run separately.
  Improving a distance updates the existing heap entry in place.
  One table per distinct destination can be expensive. For varied goals
  consider [the landmark guide](#guided-searches-and-owned-hints) on
  uniform terrain, or ordinary sliced A*.

### Reproducing the shared-goal comparison

The example uses 128 distinct starts on a 64 by 48 ground grid with
two walls, a rough patch priced at 1.75 and a road priced at 4. A tile
opens a shortcut through the first wall. Then the road price drops to
0.5. Each trial uses fair rotation with 2,048 turns per simulated frame,
4,096 nodes per slot and the same filter for both planners. Each edit
also triggers a clean rebuild. All paths from the refreshed guide must
match that rebuild exactly.

One x86-64 Linux release run with 32-bit references and HTML export gave
the following results. Each stage returned all 128 paths. Completion is
measured from the first `advance`. Time includes table preparation,
submission and the sum of scheduler advances. It excludes edits, scheduler
creation, reading and checking paths, and HTML generation.

| Scenario | Method | p95 frames | p99 frames | Turns | p95 advance (ms) | p99 advance (ms) | Total (ms) |
|---|---|---:|---:|---:|---:|---:|---:|
| Gate closed | Ordinary | 81 | 81 | 165,315 | 0.763 | 0.802 | 52.555 |
| Gate closed | New guide | 7 | 7 | 12,544 | 0.116 | 0.116 | 3.471 |
| Gate open | Ordinary | 68 | 68 | 138,780 | 0.756 | 0.780 | 44.621 |
| Gate open | Refresh | 5 | 5 | 9,578 | 0.115 | 0.115 | 2.037 |
| Cheaper road | Ordinary | 25 | 25 | 50,412 | 0.597 | 0.650 | 13.458 |
| Cheaper road | Refresh | 5 | 5 | 9,024 | 0.109 | 0.109 | 2.626 |

The first table took 2.742 ms to build, expanded 11,504 portal labels
and reserved 786,432 bytes. Each scheduler reserved 31,040,000 bytes.
Opening the gate took 1.477 ms to refresh versus 2.734 ms to rebuild.
All 11,504 prior suffixes seeded the refresh, which expanded 2,608 labels.
Repricing the road took 2.107 ms versus 2.606 ms to rebuild. It reused
6,463 suffixes and expanded 7,915 labels. Scanning and retaining paths
can offset the savings on broad edits. Time varies with load, and the
small frame counts put the highest percentiles at the maximum.

| Scenario | Total ordinary cost | Total guide cost | Trips above ordinary | Cheaper than prior path |
|---|---:|---:|---:|---:|
| Gate closed | 11,246.550 | 10,702.714 | 0 | — |
| Gate open | 9,810.864 | 9,443.325 | 0 | 113 |
| Cheaper road | 7,175.796 | 6,681.898 | 0 | 128 |

Every comparison prices both paths under the current filter and uses a
0.0001 absolute tolerance. The prior path column compares against the
previous stage's guided route, still traversable after each edit. These
are measurements on one generated district with a shared destination.

## Preparing several destinations across frames

Use [`GoalGuideBuilder`](../src/detour/scheduler/goal/builder.rs) to reserve
storage once and spread a new table or a refresh across frames. The builder
owns its work buffers and a copy of the filter. It releases the mesh borrow
between calls. Start with `GoalGuideBuilder::new(nav, goal, &to, filter, max_links)?`
or `GoalGuideBuilder::refresh(nav, old.clone(), filter, max_links)?`. Keep
the builder in a job slot. This helper takes the job out of the slot on
completion or error and restores it when the budget runs out.

```rust
use navmesh_rs::detour::{GoalGuide, GoalGuideBuilder, NavMesh};
use navmesh_rs::{Budget, Error};
use std::sync::Arc;

fn prepare_step(
    nav: &NavMesh, job: &mut Option<GoalGuideBuilder>, budget: &mut Budget,
) -> Result<Option<Arc<GoalGuide>>, Error> {
    let Some(mut work) = job.take() else { return Ok(None) };
    if work.advance(nav, budget)?.is_done() {
        return Ok(Some(Arc::new(work.finish(nav)?)));
    }
    *job = Some(work);
    Ok(None)
}
```

- A unit visits one slot, unallocated page, polygon, link, portal, suffix
  stack entry, sort sift, queue pop, edge relaxation or state transition.
  A unit can include logarithmic heap or binary search work. Global
  off-mesh links use binary search for reciprocal landings. Managed links
  check both ground endpoints during filtering. Scanning links,
  checking exits, sorting, retaining old suffixes, verifying lengths and
  any corrective second pass all consume budget. A zero allowance does
  no construction. Use a fresh `Budget` next frame or share the remainder
  of an existing one. The work limit cannot guarantee a wall-clock deadline.
- Set `max_links` to an upper bound on **passable directed links before
  deduplication**. Include both directions when present, additional
  cross-tile neighbors and off-mesh links. For a price-only refresh
  `old.portals()` suffices. If the bound is too small, restart with more
  space after `Error::LimitExceeded`. An isolated goal needs zero links.
- Constructors check the endpoint and filter and reserve a portal and
  three `usize` entries per allowed link. Refresh also reserves two
  `usize` entries per old portal. `reserved_bytes()` includes the new
  table and scratch arrays. Add the previous table separately. Advances
  never grow these arrays. Finishing moves the new table at full capacity
  and frees scratch space. Reservation, freeing, and wrapping the table
  in `Arc` are outside the budget. Drop a job to cancel it.
- Recheck the intended filter when it changes mid-build. Each job keeps
  the original prices and masks. Mesh identity, structural, state and query
  configuration changes return `Error::MeshChanged` on advance or finish.
  After a change, resolve the destination again and restart preparation.
  [Start trips immediately](#routing-while-guides-build) while waiting
  for a matching table. Frequent streaming can repeatedly invalidate
  preparation.

### Mixed destination workload

The [example](../examples/mixed_goals.rs) rotates a preparation allowance
among three destinations on a 32 by 24 grid. It starts with one crossing
in a wall, streams in a second crossing, lowers the road price from 3 to
0.5, then unloads and restores an unchanged tile. Each trial submits 96
different starts, 32 per destination. Each path slot has 1,024 nodes and
the scheduler gets 1,024 turns per simulated frame.

```sh
cargo run --locked --release -p navmesh-rs --no-default-features --features std,detour --example mixed_goals -- 1024
```

The last argument sets preparation units **per advance**, independent
of the path scheduler. Each step runs one builder, then rotates to the
next destination. A frame can run several such steps. The example reports
preparation separately and checks all resulting paths against fresh
blocking builds. It also recomputes traversal costs under the current filter.

One x86-64 Linux release run with 32-bit references measured the following
preparation costs. Setup, summed advances and finish include all three
builders. The p95, p99 and maximum are individual preparation advances.
The eager column totals three blocking builds in the first stage and
three blocking refreshes thereafter.

| Stage | Steps | Setup (µs) | Advances (ms) | Finish (µs) | p95 (µs) | p99 (µs) | Max (µs) | Eager (ms) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Gate closed | 117 | 34.4 | 3.238 | 3.6 | 49.9 | 59.4 | 59.4 | 1.802 |
| Gate opened | 129 | 7.1 | 2.519 | 4.7 | 52.2 | 61.7 | 61.7 | 0.818 |
| Road discount | 119 | 5.9 | 2.099 | 5.9 | 38.0 | 55.8 | 55.8 | 0.981 |
| Unchanged reload | 105 | 5.9 | 1.839 | 4.7 | 52.2 | 62.9 | 84.3 | 0.511 |

Completion frames count from the first scheduler advance **after all
three tables were ready**. Starting from scratch with only one preparation
step per frame would add the full step count above. Prepare destinations
ahead of demand or run multiple steps per frame if that delay is too long.

| Stage | Ordinary p95 / p99 frames | Guided p95 / p99 frames | Ordinary turns | Guided turns | Ordinary cost | Guided cost |
|---|---:|---:|---:|---:|---:|---:|
| Gate closed | 31 / 31 | 5 / 5 | 31630 | 4496 | 3902.668 | 3654.295 |
| Gate opened | 21 / 21 | 4 / 4 | 21265 | 3812 | 3317.021 | 3210.467 |
| Road discount | 16 / 16 | 4 / 4 | 16282 | 3886 | 2946.234 | 2769.850 |
| Unchanged reload | 16 / 16 | 4 / 4 | 16282 | 3886 | 2946.234 | 2769.850 |

All 384 completed corridors matched fresh builds exactly. None exceeded
the ordinary route cost by more than 0.0001. The three builders together
reserved 663,552 bytes initially and up to 799,200 bytes during refresh,
plus 442,368 bytes for the prior tables. After an unchanged reload they
retained all 8,478 suffixes with zero expansions. Discovery, sorting and
checks still consumed 105 steps.

Slicing reduced the longest single preparation call while increasing
aggregate preparation time. The longest single eager build or refresh
in each stage took 613, 297, 418 and 179 µs respectively. Across the four
stages, preparation plus submission and scheduler advances took 3.645,
2.839, 2.429 and 2.164 ms. Ordinary submission and advances took 10.556,
6.378, 4.853 and 4.591 ms. These sums exclude world edits, scheduler
creation, retrieving results and checking paths. Time varies with load.
Use the work counts and rerun the example on your target hardware.

## Routing while guides build

Use [`PathScheduler::submit_to_goal_slot`](../src/detour/scheduler/goal/background.rs)
when paths need to start before destination tables are ready. Each path
joins the same rotation as ordinary jobs. Each frame spends the path
budget first, then a separate allowance on preparation. Both run on the
calling thread. No worker or synchronization is required.

1. Reserve destination slots on an idle scheduler. `prepare_goal` accepts
   a new or partially advanced builder, including a refresh. It reserves a
   private publication handle. [Size the builder](#preparing-several-destinations-across-frames)
   for the map's directed links before deduplication.
2. Submit trips using the same mesh, filter, goal polygon and destination
   point. The ordinary quantum defaults to one. A larger `set_quantum`
   lets an early job run for longer and may delay a later short trip.
   Use [a boost](#urgent-arrivals) for urgent jobs behind a backlog.
3. Call `advance_with_goals` each frame. `PathFrame::turns` measures path
   work. `goal_steps` measures separate builder units, rotating destinations
   after at most 256 units or at the end of the allowance. Either budget
   can be zero. Completed tables become available at the next path turn.
   Continue while `pending_goals() != 0` even after the last path if the
   tables will be useful later. Ordinary `advance` runs paths alone.
4. Read and remove results as usual. Inspect `goals_prepared` and
   `goals_failed` for the frame. `prepared_goal(slot)` returns `Ok(None)`
   while building, a borrowed `Arc` when done, or the stored error. Empty
   slots and out-of-range indices return `Error::InvalidRef` on lookup.
   On an edit, clone the previous published handle for
   `GoalGuideBuilder::refresh`. Re-resolve the endpoint if it retired.
   To abandon preparation call `clear_goal`.

### Urgent arrivals

Call `paths.boost_urgent(&handle, 256)?` after any submission, or for an
existing job whose priority changed. A boost gives the job up to 256
extra scheduling opportunities in this example. It takes the next path
turn unless the previous turn was already boosted. Boosted turns
alternate with ordinary turns
without changing the order, quantum or position of the ordinary queue.
The job can also receive its normal turns. With continuous demand, each
pair of turns includes at least one ordinary turn.

There is one active boost per scheduler. A busy boost or ready job
returns `Ok(false)`. The job keeps its ordinary place. Completion,
cancellation and spending the boost release it. Cancelling and boosting
a new job cannot skip an ordinary turn owed to a nonempty queue. The
boost uses existing path slots, so reserve capacity for a late arrival.
It works with both advance methods and consumes the regular path budget.
`PathFrame::urgent_turns` is a subset of `turns`.

### Adoption and fallback

A cold job uses ordinary sliced A* on its scheduled turns. If a matching
table becomes available during search, each adoption turn checks one
start exit, with a binary search on the first turn. A start without exits
costs one check. `goal_checks` is part of the path budget. A full route
that fits commits to the table and increments `goal_adoptions`. Emission
takes one turn per polygon. Submissions to a warm slot already check exits
during admission, exactly like `submit_to_goal`. Both kinds of direct
completion increment `goal_routes`.

A failed, cancelled, mismatched or replaced table leaves the original
search frontier intact. So does a route that cannot fit. A job already
reconstructing a path stays with its original result, including partial
status. Adoption needs no queue scan, path restart or new allocation
in the frame call. Publishing a table or failing releases scratch space.
Slot replacement is immediate. Explicit cancellation can scan the
destination queue. The scheduler's `reserved_bytes()` includes active
builder arrays. Count published and prior tables separately.

Preparation requires an unchanged mesh and matching filter. A stale
builder reports `Error::MeshChanged` when given work. The original ground
search can still survive an unrelated reload under ordinary streaming
rules. Removing a discovered tile, changing a filter revision or editing
polygon state can invalidate the search too. After adoption **any mesh
edit** invalidates the direct job through retrieval. Recheck status after
edits, remove stale handles and submit new ones. Published snapshots
remain accessible for refresh. Use `is_current` before using one directly.
If every route must use the guide's weighted cost model, prepare it before
submitting those routes. A trip that finishes during preparation can
follow ordinary A* and miss a cheaper corridor.

### Cold starts and frame CPU

Run the [background example](../examples/background_goals.rs) on the same
[96 trips to three destinations](#mixed-destination-workload). Each policy
uses 1,024 path turns per frame and a quantum of 256. All trips start
together except in the [late-arrival comparison](#a-late-trip-behind-95-earlier-submissions).
The cold and refresh policies get 16,384 **additional**
builder units per frame, shared across all three goals. The smaller-slice
comparison gets 4,096. Warm calls start with three eager guides ready.

```sh
cargo run --locked --release -p navmesh-rs --no-default-features --features std,detour --example background_goals
```

One x86-64 Linux release run with 32-bit references measured the following.
The first submitted path finished in **frame 1** in each row below.
**First table** counts from the same start. A table published in
frame 8 can help a pending path in frame 9. **Switched** counts searches
that adopted a table after submission. All warm trips used a table from
the start.

| Stage | Policy | First table | Switched | Path p95 / p99 (frames) | Frame CPU p95 / p99 (µs) | Total CPU (ms) | Cost |
|---|---|---:|---:|---:|---:|---:|---:|
| Gate closed | Ordinary | — | — | 31 / 31 | 278 / 322 | 7.595 | 3902.668 |
|  | Warm | ready | — | 5 / 5 | 58 / 58 | 0.286 | 3654.295 |
|  | Cold | 8 | 70 | 12 / 12 | 872 / 872 | 5.550 | 3673.040 |
| Gate opened | Ordinary | — | — | 21 / 21 | 286 / 311 | 5.247 | 3317.021 |
|  | Warm | ready | — | 4 / 4 | 56 / 56 | 0.241 | 3210.467 |
|  | Cold | 8 | 64 | 11 / 11 | 845 / 845 | 5.364 | 3240.635 |
|  | Refresh | 8 | 60 | 12 / 12 | 831 / 831 | 4.807 | 3247.664 |
| Road discount | Ordinary | — | — | 16 / 16 | 254 / 254 | 3.696 | 2946.234 |
|  | Warm | ready | — | 4 / 4 | 56 / 56 | 0.257 | 2769.850 |
|  | Cold | 8 | 49 | 11 / 11 | 829 / 829 | 5.122 | 2889.102 |
|  | Refresh | 7 | 49 | 10 / 11 | 771 / 771 | 4.202 | 2886.587 |
| Unchanged reload | Ordinary | — | — | 16 / 16 | 340 / 340 | 4.149 | 2946.234 |
|  | Warm | ready | — | 4 / 4 | 60 / 60 | 0.266 | 2769.850 |
|  | Cold | 8 | 49 | 11 / 11 | 849 / 849 | 5.296 | 2889.102 |
|  | Refresh | 7 | 55 | 10 / 10 | 852 / 852 | 3.606 | 2873.043 |

Frame CPU measures the calling thread during a scheduler advance, including
preparation, publication and scratch release. It counts preparation-only
frames even when all paths are back. Total CPU adds goal slot and builder
setup and path submission. Warm totals exclude the three eager builds
(1.681, 1.661, 1.693 and 1.686 ms per stage). All totals exclude the
common scheduler allocation, world edits, result collection and cost
checks. Each burst has only 4–31 frames, so nearest-rank p99 is also the
maximum. Rerun on the target machine. The CPU timer needs Unix or Windows.

The cold policy shortened completion tails by spending more CPU per
frame. It also spent more total CPU than ordinary searches in three
stages. Reducing the preparation budget to 4,096 cut frame p99 to
453–470 µs, but the first table arrived in frame 29. Only nine paths
switched in the first stage and none in the other stages. Path p99 was
30, 21, 16 and 16 frames. For occasional requests with little CPU to
spare, ordinary searches can be a better fit.

Cost sums the 96 complete corridors under that stage's filter. Each of
the 1,056 cold, refresh and smaller-slice results matched either the warm
or ordinary corridor. None exceeded its ordinary cost by more than
0.0001 on this grid. Warm totals were lower than cold totals in every
stage because some trips finished before they could switch.

### A late trip behind 95 earlier submissions

The example also holds back trip zero on the closed grid. It starts
95 requests and advances one frame before submitting this same trip.
The first table still arrives at the end of frame 8. The example reports
`first_request` as the completion frame for trip zero, counted from the
start of the burst. Subtract the arrival offset of one frame to get the
wait below.

| Policy | Wait (frames) | Boosted turns | Burst p95 / p99 (frames) | Frame CPU p99 (µs) | Cost |
|---|---:|---:|---:|---:|---:|
| Ordinary rotation during build | 11 | 0 | 12 / 12 | 831 | 3671.283 |
| Boost during build | 1 | 115 | 12 / 12 | 781 | 3673.040 |

The boost drew 115 turns from that frame's 1,024 path turns. Other jobs
still received the remaining 909 turns. Individual jobs can finish later
or switch to a different corridor as the tables become available. The
boost increased the total cost by 1.757 across 96 paths. Both runs
matched the ordinary or warm corridor on every trip and no trip exceeded
its ordinary cost by more than 0.0001. The CPU samples are too few to
attribute the difference in frame CPU to the boost.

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
