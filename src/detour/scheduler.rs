//! Fair frame scheduling for independent, checked sliced A* jobs.

use alloc::{sync::Arc, vec::Vec};
use core::{hash::Hash, mem};

use super::node::{NODE_CLOSED, NodePool};
use super::{
    DefaultFilter, DetachedQuery, EdgeKind, NavMesh, POLYTYPE_GROUND, PolyRef, QueryFilter, Status,
};
use crate::{Budget, Error};

mod goal;
pub use goal::{GoalGuide, GoalGuideBuilder};
mod guide;
pub(super) use guide::Guidance;
pub use guide::RouteGuide;
mod repair;
use repair::Repair;

/// Identifies one submission to a [`PathScheduler`]. Clones identify the same
/// job. Handles from other schedulers and removed jobs are rejected.
#[derive(Clone, Debug)]
pub struct PathHandle {
    owner: Arc<()>,
    index: usize,
    generation: u64,
}

impl PartialEq for PathHandle {
    fn eq(&self, other: &Self) -> bool {
        self.index == other.index
            && self.generation == other.generation
            && Arc::ptr_eq(&self.owner, &other.owner)
    }
}
impl Eq for PathHandle {}

impl Hash for PathHandle {
    fn hash<H: core::hash::Hasher>(&self, state: &mut H) {
        Arc::as_ptr(&self.owner).hash(state);
        self.index.hash(state);
        self.generation.hash(state);
    }
}

/// Work performed in one [`PathScheduler::advance`] or
/// [`PathScheduler::advance_with_goals`] call.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[non_exhaustive]
pub struct PathFrame {
    /// Budget units spent, including turns ending in an error.
    pub turns: u64,
    /// Subset of path turns scheduled by [`PathScheduler::boost_urgent`].
    pub urgent_turns: u64,
    /// A* nodes expanded.
    pub expansions: u64,
    /// Subset of expansions using a shared tile guide.
    pub guided_expansions: u64,
    /// Guided searches that switched back to ordinary A* this frame.
    pub guide_fallbacks: usize,
    /// Turns spent retiring a guided search and starting ordinary A*.
    pub guide_resets: u64,
    /// Completed paths emitted directly from a shared destination guide.
    pub goal_routes: usize,
    /// Path turns spent trying an exit from a newly prepared goal table.
    pub goal_checks: u64,
    /// Pending A* searches that adopted a newly available goal table.
    pub goal_adoptions: usize,
    /// Work spent on the **separate** preparation budget in
    /// [`PathScheduler::advance_with_goals`]. Excluded from `turns`.
    pub goal_steps: u64,
    /// Background tables published this frame.
    pub goals_prepared: usize,
    /// Background tables that failed or went stale this frame.
    pub goals_failed: usize,
    /// Turns spent indexing and copying owned hints before validation.
    pub preparation_steps: u64,
    /// Search nodes checked for unloaded borders on partial paths.
    pub border_checks: u64,
    /// Polygon references written during incremental path reconstruction.
    pub emitted: u64,
    /// Polygons of previous corridors checked, including their incoming portals.
    pub hint_checks: u64,
    /// Turns spent initializing or rejecting a bridge or retiring up to 32 nodes.
    pub repair_steps: u64,
    /// Previous corridors validated intact this frame.
    pub revalidated: usize,
    /// Completed corridors with a newly searched middle section.
    pub repaired: usize,
    /// Repairs switched to a full search this frame.
    pub fallbacks: usize,
    /// Successful results made ready, including partial paths.
    pub completed: usize,
    /// Failed or stale results made ready.
    pub failed: usize,
}

/// A finished corridor borrowed from a [`PathScheduler`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ScheduledPath<'a> {
    /// Check for [`Status::PARTIAL_RESULT`], [`Status::OUT_OF_NODES`] and
    /// [`Status::UNLOADED_BORDER`] before using the corridor.
    pub status: Status,
    /// Polygon references from the start to the goal or closest reached polygon.
    pub path: &'a [PolyRef],
}

/// Fixed-capacity round-robin scheduling for sliced A* with path options zero.
///
/// Each [`Budget`] unit buys one turn for one job, across calls and frames:
/// one expansion, one partial-path border check, one emitted polygon, or
/// a failed validation. Optional [repairs](Self::submit_repair) also charge
/// for validating each hint polygon and starting or resetting a search.
/// Owned hints charge a turn per eight heap operations during preparation.
/// A guided retry retires at most 32 nodes per turn. Ready jobs never
/// consume turns. No full queue scans or allocation are required in `advance`.
/// Turn counts measure logical work. Expansion time varies with link count,
/// node pool lookups, open list updates and the caller's filter. Border checks
/// can depend on the column's layer count, including the configured
/// `max_layers` for keyed meshes. Tile changes may require checking the bounded
/// removal history. See [`super::REMOVAL_LOG_CAPACITY`].
///
/// All jobs share the filter and revision passed to `advance`. Use a separate
/// scheduler for different simultaneous filter rules. Observe the revision
/// contract of [`DetachedQuery::attach`]. If a custom filter depends on mesh
/// topology, change its revision whenever a tile edit can affect its pass
/// decisions or traversal costs, even for an untouched tile. Streaming follows
/// [`DetachedQuery::attach_streaming`], so a new route may be missed. Once a
/// partial path enters finalization it requires an unchanged structural epoch
/// so border checks cannot combine different versions of the mesh.
///
/// Use [`Self::boost_urgent`] to expedite a late arrival. Use
/// [`Self::advance_with_goals`] for weighted shared destinations with
/// a separate preparation allowance. Checking an exit during adoption
/// consumes one path turn.
///
/// Pick [`Self::next_ready`] or poll a specific [`Self::result`]. Each
/// result retains its slot until [`Self::remove`], even after an error.
/// Explicitly remove jobs that no longer matter to cancel them immediately.
/// The scheduler never retains a mesh borrow between calls.
pub struct PathScheduler {
    owner: Arc<()>,
    slots: Vec<Slot>,
    free: Vec<usize>,
    pending: List,
    ready: List,
    quantum: u16,
    consecutive: u16,
    // Urgent turns leave the ordinary queue and its current quantum intact.
    urgent: Option<(usize, u16)>,
    ordinary_due: bool,
    background: goal::Background,
}

impl PathScheduler {
    /// Preallocates one query, up to `max_nodes` output references and a
    /// sparse tile index per slot. Storage scales with `capacity * max_nodes`,
    /// independent of the mesh's tile slot range. Zero capacity is invalid.
    pub fn new(nav: &NavMesh, capacity: usize, max_nodes: usize) -> Result<Self, Error> {
        if capacity == 0 || !(1..=0xffff).contains(&max_nodes) {
            return Err(Error::InvalidParameter("scheduler capacity or node count"));
        }
        let mut slots = reserved(capacity)?;
        let mut free = reserved(capacity)?;
        for i in 0..capacity {
            let mut path = reserved(max_nodes)?;
            path.resize(max_nodes, 0);
            slots.push(Slot {
                query: DetachedQuery::new(nav, max_nodes)?,
                touched: Touched::new(max_nodes)?,
                path,
                from: max_nodes,
                strict_epoch: None,
                generation: 0,
                phase: Phase::Idle,
                repair: Repair::default(),
                guide: None,
                expansions: 0,
                prev: None,
                next: None,
            });
            free.push(capacity - i - 1);
        }
        Ok(Self {
            owner: Arc::new(()),
            slots,
            free,
            pending: List::default(),
            ready: List::default(),
            quantum: 1,
            consecutive: 0,
            urgent: None,
            ordinary_due: false,
            background: goal::Background::default(),
        })
    }

    /// Give a pending job up to `turns` consecutive turns before rotating.
    /// The default of one alternates jobs after every turn. Larger quanta
    /// let the first arrivals finish sooner in a burst of long routes, but
    /// can delay short jobs at the back. The quantum spans frame boundaries.
    /// The frame budget always wins. Zero is rejected.
    pub fn set_quantum(&mut self, turns: u16) -> Result<(), Error> {
        if turns == 0 {
            return Err(Error::InvalidParameter("zero path quantum"));
        }
        self.quantum = turns;
        if self.consecutive >= turns {
            if let Some(i) = self.pending.head {
                self.pending.remove(&mut self.slots, i);
                self.pending.push(&mut self.slots, i);
            }
            self.consecutive = 0;
        }
        Ok(())
    }

    /// Give a pending job up to `turns` extra opportunities at the front
    /// of the queue, alternating with ordinary round-robin turns. These
    /// consume the **same** path budget in both [`Self::advance`] and
    /// [`Self::advance_with_goals`]. They preserve the ordinary queue order
    /// and do not consume its current quantum. The job still receives its
    /// regular turns. This call does no pathfinding or allocation.
    ///
    /// Call immediately after any submission, or for a pending job that
    /// becomes urgent. Returns `Ok(false)` when a boost is already active
    /// or the requested job is ready. A zero allowance is invalid.
    /// Completion, removal or spending the last boosted turn releases
    /// the boost. While work remains, a boosted turn is always followed
    /// by an ordinary one, even across frames and repeated boosts.
    pub fn boost_urgent(&mut self, handle: &PathHandle, turns: u16) -> Result<bool, Error> {
        let i = self.index(handle)?;
        if turns == 0 {
            return Err(Error::InvalidParameter("zero urgent turns"));
        }
        if self.urgent.is_some() || matches!(self.slots[i].phase, Phase::Ready(_)) {
            return Ok(false);
        }
        self.urgent = Some((i, turns));
        Ok(true)
    }

    /// Maximum number of pending and ready jobs combined.
    pub fn capacity(&self) -> usize {
        self.slots.len()
    }

    /// Total A* expansions so far for this handle, including failed
    /// attempts before fallback. Available until [`Self::remove`].
    pub fn expansions(&self, handle: &PathHandle) -> Result<u64, Error> {
        Ok(self.slots[self.index(handle)?].expansions)
    }

    /// Heap capacity in bytes of the scheduler's vectors, including node
    /// pools, queued paths and any owned hints. Excludes allocator overhead,
    /// the mesh and shared [`RouteGuide`] or [`GoalGuide`] tables. Includes
    /// background slot storage and pending builder arrays, excluding shared
    /// handles and published guide tables. Scans all path and goal slots.
    pub fn reserved_bytes(&self) -> usize {
        self.background.reserved_bytes()
            + self.free.capacity() * size_of::<usize>()
            + self.slots.capacity() * size_of::<Slot>()
            + self
                .slots
                .iter()
                .map(|slot| {
                    slot.query.reserved_bytes()
                        + slot.path.capacity() * size_of::<PolyRef>()
                        + slot.touched.forks.capacity() * size_of::<Fork>()
                        + slot.repair.reserved_bytes()
                })
                .sum::<usize>()
    }

    /// Number of jobs still requiring turns.
    pub fn pending(&self) -> usize {
        self.pending.len
    }

    /// Number of finished jobs, including failures.
    pub fn ready(&self) -> usize {
        self.ready.len
    }

    fn handle(&self, index: usize) -> PathHandle {
        PathHandle {
            owner: self.owner.clone(),
            index,
            generation: self.slots[index].generation,
        }
    }

    fn index(&self, handle: &PathHandle) -> Result<usize, Error> {
        if !Arc::ptr_eq(&self.owner, &handle.owner)
            || self.slots[handle.index].generation != handle.generation
            || matches!(self.slots[handle.index].phase, Phase::Idle)
        {
            return Err(Error::InvalidRef);
        }
        Ok(handle.index)
    }

    /// Initialize a job at the back of the queue. Returns [`Error::LimitExceeded`]
    /// if every slot is pending or ready. Submission includes a node hash table
    /// reset proportional to its configured capacity, outside the frame budget.
    #[allow(clippy::too_many_arguments)]
    pub fn submit(
        &mut self,
        nav: &NavMesh,
        start: PolyRef,
        end: PolyRef,
        start_pos: &[f32; 3],
        end_pos: &[f32; 3],
        filter: &dyn QueryFilter,
        filter_revision: u64,
    ) -> Result<PathHandle, Error> {
        let i = *self.free.last().ok_or(Error::LimitExceeded)?;
        let job = &mut self.slots[i];
        let generation = job.generation.checked_add(1).ok_or(Error::SizeOverflow)?;
        job.query.reset();
        let state = job
            .query
            .attach_streaming(nav, filter_revision)?
            .init_sliced_find_path(start, end, start_pos, end_pos, filter, 0)?;
        job.touched.clear();
        job.from = job.path.len();
        job.strict_epoch = None;
        job.repair.active = false;
        job.generation = generation;
        job.expansions = 0;
        job.phase = if state.is_in_progress() {
            Phase::Search
        } else {
            Phase::Emit(None)
        };
        self.free.pop();
        self.pending.push(&mut self.slots, i);
        Ok(self.handle(i))
    }

    /// Submit a fresh search with shared tile-distance priorities. The
    /// guide never restricts the search region or bypasses the filter.
    /// A missing route or node exhaustion triggers an ordinary search,
    /// including normal partial-path diagnostics, within the turn budget.
    ///
    /// The hop estimate can overestimate travel. Route references and cost
    /// can differ from [`Self::submit`]. Use the ordinary path when cost
    /// sensitivity or matching the standard sliced result matters.
    ///
    /// A stale or foreign guide, or a filter without a positive finite
    /// [`QueryFilter::uniform_cost`], falls back at submission. An accepted
    /// job keeps its ordering hint across unrelated streaming edits, with
    /// exactly the same checked references and revisions as ordinary jobs.
    #[allow(clippy::too_many_arguments)]
    pub fn submit_guided(
        &mut self,
        nav: &NavMesh,
        start: PolyRef,
        end: PolyRef,
        start_pos: &[f32; 3],
        end_pos: &[f32; 3],
        filter: &dyn QueryFilter,
        filter_revision: u64,
        guide: &Arc<RouteGuide>,
    ) -> Result<PathHandle, Error> {
        let guidance = Guidance::new(guide, nav, filter, *start_pos, end);
        let id = self.submit(nav, start, end, start_pos, end_pos, filter, filter_revision)?;
        self.slots[id.index].guide = guidance;
        Ok(id)
    }

    /// Route to a shared destination under a [`DefaultFilter`]. Both endpoints
    /// must pass the filter and all its area prices must be finite and positive.
    /// Use the same filter semantics and revision for [`Self::advance`].
    ///
    /// Admission checks the [`GoalGuide`] and prices the exits from the start
    /// polygon. A match needs one turn per emitted polygon and no A* nodes
    /// beyond initialization. Any mesh edit invalidates such a job through
    /// retrieval, even on an unrelated tile. Refresh the table and resubmit
    /// after an edit. [`PathFrame::goal_routes`] counts direct completions.
    ///
    /// A stale or foreign table, a changed endpoint or filter, an unreachable
    /// route, a route longer than the output capacity or a single-polygon
    /// trip uses [`Self::submit`] with its usual streaming and cost behavior.
    #[allow(clippy::too_many_arguments)]
    pub fn submit_to_goal(
        &mut self,
        nav: &NavMesh,
        start: PolyRef,
        end: PolyRef,
        start_pos: &[f32; 3],
        end_pos: &[f32; 3],
        filter: &DefaultFilter,
        filter_revision: u64,
        guide: &Arc<GoalGuide>,
    ) -> Result<PathHandle, Error> {
        let route = goal::Route::select(
            guide,
            nav,
            start,
            end,
            start_pos,
            end_pos,
            filter,
            self.slots[0].path.len(),
        )?;
        let id = self.submit(nav, start, end, start_pos, end_pos, filter, filter_revision)?;
        if let Some(route) = route {
            let job = &mut self.slots[id.index];
            job.strict_epoch = Some(nav.epoch());
            job.from = route.offset();
            job.phase = Phase::Goal(route);
        }
        Ok(id)
    }

    /// Replan between freshly resolved endpoints using a previous corridor
    /// as a hint. Supply distinct endpoints and a simple corridor, including
    /// the endpoints in order, of at most `max_nodes` references. A moving
    /// agent can pass the remaining slice starting at its current polygon.
    ///
    /// The new job checks the current filter and every forward portal. A
    /// still traversable corridor can be returned as is. Across broken links,
    /// missing tiles or blocked polygons it searches from the last good
    /// prefix polygon to the first good suffix polygon. An off-mesh hint,
    /// unusable bridge, overlap or insufficient output space falls back to
    /// the ordinary full search. Blocked ground endpoints yield
    /// [`Error::InvalidRef`]. The usual stale checks apply during and after
    /// repair. An earlier failed job remains failed.
    ///
    /// Use for continuity when a traversable route is sufficient. This can
    /// miss lower costs or shortcuts, including newly opened gates. Use
    /// [`Self::submit`] when a fresh full search is required.
    ///
    /// Admission copies the hint and sorts its indices for overlap checks
    /// outside the frame budget. Each slot reuses additional storage bounded
    /// by its longest submitted hint (at most `max_nodes` references,
    /// indices and tile index entries). To charge preparation to the
    /// frame budget use [`Self::submit_repair_owned`].
    #[allow(clippy::too_many_arguments)]
    pub fn submit_repair(
        &mut self,
        nav: &NavMesh,
        start: PolyRef,
        end: PolyRef,
        start_pos: &[f32; 3],
        end_pos: &[f32; 3],
        filter: &dyn QueryFilter,
        filter_revision: u64,
        previous: &[PolyRef],
    ) -> Result<PathHandle, Error> {
        if start == end || previous.first() != Some(&start) || previous.last() != Some(&end) {
            return Err(Error::InvalidParameter("corridor endpoints"));
        }
        let i = *self.free.last().ok_or(Error::LimitExceeded)?;
        let slot = &mut self.slots[i];
        if previous.len() > slot.path.len() {
            return Err(Error::LimitExceeded);
        }
        slot.repair.prepare(previous, *start_pos, *end_pos)?;
        slot.reserve_touched(previous.len())?;
        let id = self.submit(nav, start, end, start_pos, end_pos, filter, filter_revision)?;
        let slot = &mut self.slots[i];
        slot.repair.active = true;
        slot.phase = Phase::Check(0);
        slot.from = slot.path.len() - previous.len();
        slot.path[slot.from..].copy_from_slice(previous);
        Ok(id)
    }

    /// Reserve overlap and tile indexes for owned hints up to `len` on
    /// every slot. Call on an idle scheduler ahead of a burst to avoid
    /// allocations during [`Self::submit_repair_owned`]. Longer hints can
    /// still grow the indexes at submission, up to `max_nodes`.
    pub fn reserve_owned_repairs(&mut self, len: usize) -> Result<(), Error> {
        if self.pending() != 0 || self.ready() != 0 || len > self.slots[0].path.len() {
            return Err(Error::InvalidParameter("scheduler busy or hint capacity"));
        }
        for slot in &mut self.slots {
            slot.repair.reserve_order(len)?;
            slot.reserve_touched(len)?;
        }
        Ok(())
    }

    /// Take ownership of a previous route for a budgeted repair. Same
    /// continuity policy as [`Self::submit_repair`]. Each turn prepares at
    /// most eight indices (at most 16 heap levels each), followed by the
    /// ordinary corridor checks and repair. Duplicate polygons now fail
    /// asynchronously through [`Self::result`].
    ///
    /// The supplied vector, including spare capacity, is held until removal.
    /// Admission checks endpoints and length and pays the same fixed query
    /// reset as [`Self::submit`]. Reserve with [`Self::reserve_owned_repairs`]
    /// to avoid any additional admission allocation. No hint-length copy
    /// or sorting is performed by this call.
    #[allow(clippy::too_many_arguments)]
    pub fn submit_repair_owned(
        &mut self,
        nav: &NavMesh,
        start: PolyRef,
        end: PolyRef,
        start_pos: &[f32; 3],
        end_pos: &[f32; 3],
        filter: &dyn QueryFilter,
        filter_revision: u64,
        previous: Vec<PolyRef>,
    ) -> Result<PathHandle, Error> {
        if start == end || previous.first() != Some(&start) || previous.last() != Some(&end) {
            return Err(Error::InvalidParameter("corridor endpoints"));
        }
        let i = *self.free.last().ok_or(Error::LimitExceeded)?;
        let slot = &mut self.slots[i];
        if previous.len() > slot.path.len() {
            return Err(Error::LimitExceeded);
        }
        slot.repair.reserve_order(previous.len())?;
        slot.reserve_touched(previous.len())?;
        let id = self.submit(nav, start, end, start_pos, end_pos, filter, filter_revision)?;
        let slot = &mut self.slots[i];
        slot.phase = Phase::Prepare(0);
        slot.from = slot.path.len() - previous.len();
        slot.repair.take_path(previous, *start_pos, *end_pos);
        Ok(id)
    }

    /// Spend the available turns, stopping early when no pending jobs remain.
    /// Rotation respects [`Self::set_quantum`] even with one turn per frame.
    /// A stale job becomes a ready error when its turn arrives. This call
    /// continues ordinary searches without building or adopting tables.
    /// Use [`Self::advance_with_goals`] to also run background preparation.
    pub fn advance(
        &mut self,
        nav: &NavMesh,
        filter: &dyn QueryFilter,
        filter_revision: u64,
        budget: &mut Budget,
    ) -> PathFrame {
        self.advance_inner(nav, filter, filter_revision, budget, None)
    }

    fn advance_inner(
        &mut self,
        nav: &NavMesh,
        filter: &dyn QueryFilter,
        filter_revision: u64,
        budget: &mut Budget,
        goal_filter: Option<&DefaultFilter>,
    ) -> PathFrame {
        let mut stats = PathFrame::default();
        while let Some(head) = self.pending.head {
            if !budget.spend(1) {
                break;
            }
            stats.turns += 1;
            let boost = self.urgent.filter(|_| !self.ordinary_due);
            let i = boost.map_or(head, |(i, _)| i);
            self.ordinary_due = boost.is_some();
            if let Some((_, remaining)) = boost {
                stats.urgent_turns += 1;
                self.urgent = (remaining > 1).then_some((i, remaining - 1));
            }
            let job = &mut self.slots[i];
            let adoption = goal_filter.and_then(|rules| {
                self.background
                    .try_route(i, job, nav, rules, filter_revision, &mut stats)
            });
            let next = adoption
                .unwrap_or_else(|| job.turn(nav, filter, filter_revision, &mut stats))
                .unwrap_or_else(|e| Phase::Ready(Err(e)));
            let finished = if let Phase::Ready(result) = &next {
                if result.is_ok() {
                    stats.completed += 1;
                } else {
                    stats.failed += 1;
                }
                true
            } else {
                false
            };
            job.phase = next;
            if finished {
                self.unlink_pending(i);
                self.ready.push(&mut self.slots, i);
            } else if boost.is_none() {
                self.consecutive += 1;
                if self.consecutive == self.quantum {
                    self.consecutive = 0;
                    self.pending.remove(&mut self.slots, i);
                    self.pending.push(&mut self.slots, i);
                }
            }
        }
        stats
    }

    /// First result in completion order. Removal is explicit.
    pub fn next_ready(&self) -> Option<PathHandle> {
        self.ready.head.map(|i| self.handle(i))
    }

    /// Returns `Ok(None)` while pending. Revalidates a completed corridor
    /// against `nav` and `filter_revision` before exposing its contents.
    /// On [`Error::MeshChanged`], remove the job and resolve fresh endpoints.
    pub fn result<'a>(
        &'a self,
        nav: &'a NavMesh,
        filter_revision: u64,
        handle: &PathHandle,
    ) -> Result<Option<ScheduledPath<'a>>, Error> {
        let job = &self.slots[self.index(handle)?];
        let Phase::Ready(result) = &job.phase else {
            return Ok(None);
        };
        let status = result.clone()?;
        job.check_epoch(nav)?;
        job.query
            .validate(nav, filter_revision, true, Some(&job.touched))?;
        Ok(Some(ScheduledPath {
            status,
            path: &job.path[job.from..],
        }))
    }

    fn unlink_pending(&mut self, i: usize) {
        if self.pending.head == Some(i) {
            self.consecutive = 0;
        }
        if self.urgent.is_some_and(|(active, _)| active == i) {
            self.urgent = None;
        }
        self.pending.remove(&mut self.slots, i);
        if self.pending.head.is_none() {
            self.ordinary_due = false;
        }
    }

    /// Cancel a pending job or discard its result in constant time. All
    /// handles to that job subsequently return [`Error::InvalidRef`].
    pub fn remove(&mut self, handle: &PathHandle) -> Result<(), Error> {
        let i = self.index(handle)?;
        if matches!(self.slots[i].phase, Phase::Ready(_)) {
            self.ready.remove(&mut self.slots, i);
        } else {
            self.unlink_pending(i);
        }
        self.background.forget(i);
        self.slots[i].guide = None;
        self.slots[i].repair.release();
        self.slots[i].phase = Phase::Idle;
        self.free.push(i);
        Ok(())
    }
}

fn reserved<T>(n: usize) -> Result<Vec<T>, Error> {
    let mut v = Vec::new();
    v.try_reserve_exact(n)
        .map_err(|_| Error::AllocationFailed)?;
    Ok(v)
}

enum Phase {
    Idle,
    Prepare(usize),
    Unguided,
    Goal(goal::Route),
    Check(usize),
    Bridge,
    Retry,
    Prefix(usize),
    Search,
    Border(usize),
    Emit(Option<usize>),
    Ready(Result<Status, Error>),
    Interrupted,
}

struct Slot {
    query: DetachedQuery,
    touched: Touched,
    path: Vec<PolyRef>,
    from: usize,
    strict_epoch: Option<u64>,
    generation: u64,
    phase: Phase,
    repair: Repair,
    guide: Option<Guidance>,
    expansions: u64,
    prev: Option<usize>,
    next: Option<usize>,
}

impl Slot {
    // A previous corridor and a new bridge can touch distinct tiles.
    // Replace idle storage directly, without copying an empty index.
    fn reserve_touched(&mut self, len: usize) -> Result<(), Error> {
        self.touched.clear();
        let needed = self.path.len() + len - 1;
        if self.touched.forks.capacity() < needed {
            self.touched.forks = reserved(needed)?;
        }
        Ok(())
    }

    fn check_epoch(&self, nav: &NavMesh) -> Result<(), Error> {
        if self.strict_epoch.is_some_and(|epoch| epoch != nav.epoch()) {
            return Err(Error::MeshChanged);
        }
        Ok(())
    }

    fn turn(
        &mut self,
        nav: &NavMesh,
        filter: &dyn QueryFilter,
        revision: u64,
        stats: &mut PathFrame,
    ) -> Result<Phase, Error> {
        self.check_epoch(nav)?;
        // Leave the job linked but unusable if a user filter unwinds halfway
        // through a node expansion, before its touched tiles can be recorded.
        let phase = mem::replace(&mut self.phase, Phase::Interrupted);
        let mut guard = self
            .query
            .attach_checked(nav, revision, true, Some(&self.touched))?;
        let q = &mut *guard;
        match phase {
            Phase::Goal(mut route) => {
                let ready = route.emit(&mut self.path)?;
                stats.emitted += 1;
                if ready {
                    stats.goal_routes += 1;
                    Ok(Phase::Ready(Ok(Status::OK)))
                } else {
                    Ok(Phase::Goal(route))
                }
            }
            Phase::Prepare(at) => {
                let next = self.repair.prepare_step(at, &mut self.path[self.from..])?;
                stats.preparation_steps += 1;
                Ok(next)
            }
            Phase::Unguided => {
                stats.guide_resets += 1;
                if !q.node_pool.discard_batch() {
                    return Ok(Phase::Unguided);
                }
                let start = self.guide.take().ok_or(Error::Failed)?.start;
                let old = mem::take(&mut q.query);
                self.touched.clear();
                q.init_sliced_find_path(
                    old.start_ref,
                    old.end_ref,
                    &start,
                    &old.end_pos,
                    filter,
                    0,
                )?;
                Ok(Phase::Search)
            }
            Phase::Check(i) => {
                let next = self.repair.check(i, q, filter, &mut self.touched, stats)?;
                if !self.repair.active {
                    self.from = self.path.len();
                    self.touched.clear();
                }
                Ok(next)
            }
            Phase::Bridge | Phase::Retry => {
                stats.repair_steps += 1;
                let next = self.repair.begin(
                    q,
                    filter,
                    &mut self.from,
                    self.path.len(),
                    matches!(phase, Phase::Retry),
                )?;
                if !self.repair.active {
                    self.touched.clear();
                }
                Ok(next)
            }
            Phase::Prefix(n) => {
                self.from -= 1;
                self.path[self.from] = self.repair.prefix(n - 1);
                stats.emitted += 1;
                if n == 1 {
                    stats.repaired += 1;
                    Ok(Phase::Ready(Ok(Status(q.query.status))))
                } else {
                    Ok(Phase::Prefix(n - 1))
                }
            }
            Phase::Search => {
                let before = q.node_pool.used().len();
                let (state, expanded) = q.update_sliced_guided(1, filter, self.guide.as_ref())?;
                if self.guide.is_some() {
                    stats.guided_expansions += expanded as u64;
                }
                self.expansions = self.expansions.saturating_add(expanded as u64);
                stats.expansions += expanded as u64;
                for node in &q.node_pool.used()[before..] {
                    let (_, p) = nav.tile_and_poly_by_ref(node.id)?;
                    self.touched.off_mesh |= p.poly_type() != POLYTYPE_GROUND;
                    self.touched.insert(nav.decode_poly_id_tile(node.id));
                }
                if state.is_in_progress() {
                    return Ok(Phase::Search);
                }
                let last = q.query.last_best_node.ok_or(Error::Failed)?;
                if self.guide.is_some()
                    && (q.node_pool.nodes[last].id != q.query.end_ref
                        || state.has_detail(Status::OUT_OF_NODES))
                {
                    stats.guide_fallbacks += 1;
                    return Ok(Phase::Unguided);
                }
                if self.repair.active
                    && (q.node_pool.nodes[last].id != q.query.end_ref
                        || state.has_detail(Status::OUT_OF_NODES)
                        || self.touched.off_mesh)
                {
                    stats.fallbacks += 1;
                    return Ok(Phase::Retry);
                }
                if q.node_pool.nodes[last].id != q.query.end_ref {
                    q.query.status |= Status::PARTIAL_RESULT;
                    self.strict_epoch = Some(nav.epoch());
                    if nav.has_unloaded() {
                        return Ok(Phase::Border(0));
                    }
                }
                Ok(Phase::Emit(Some(last)))
            }
            Phase::Border(i) => {
                stats.border_checks += 1;
                let nodes = q.node_pool.used();
                let node = nodes.get(i).ok_or(Error::Failed)?;
                let (tile, poly) = nav.tile_and_poly_by_ref(node.id)?;
                let ip = nav.decode_poly_id_poly(node.id) as usize;
                if node.flags & NODE_CLOSED != 0
                    && (0..usize::from(poly.vert_count)).any(|edge| {
                        matches!(nav.edge_kind(tile, ip, edge), EdgeKind::UnloadedBorder(_))
                    })
                {
                    q.query.status |= Status::UNLOADED_BORDER;
                } else if i + 1 < nodes.len() {
                    return Ok(Phase::Border(i + 1));
                }
                Ok(Phase::Emit(q.query.last_best_node))
            }
            Phase::Emit(at) => {
                // Fill from the back. A cycle cannot walk or write past
                // the pool capacity even with an invalid custom cost model.
                let (id, parent) = match at {
                    Some(i) => {
                        let n = q.node_pool.used().get(i).ok_or(Error::Failed)?;
                        (n.id, NodePool::at_idx(n.pidx))
                    }
                    None => (q.query.start_ref, None),
                };
                if self.repair.active && !self.repair.fits(id, self.from) {
                    stats.repair_steps += 1;
                    stats.fallbacks += 1;
                    return Ok(Phase::Retry);
                }
                self.from = self.from.checked_sub(1).ok_or(Error::Failed)?;
                self.path[self.from] = id;
                stats.emitted += 1;
                if parent.is_some() {
                    Ok(Phase::Emit(parent))
                } else if id == q.query.start_ref {
                    Ok(self.repair.before(Status(q.query.status), stats))
                } else {
                    Err(Error::Failed)
                }
            }
            _ => Err(Error::Failed),
        }
    }
}

// One slot belongs to exactly one list or the free stack. Removal never
// scans inactive slots, and new arrivals always go behind waiting jobs.
#[derive(Default)]
struct List {
    head: Option<usize>,
    tail: Option<usize>,
    len: usize,
}

impl List {
    fn push(&mut self, slots: &mut [Slot], i: usize) {
        slots[i].prev = self.tail;
        slots[i].next = None;
        if let Some(prev) = self.tail {
            slots[prev].next = Some(i);
        } else {
            self.head = Some(i);
        }
        self.tail = Some(i);
        self.len += 1;
    }

    fn remove(&mut self, slots: &mut [Slot], i: usize) {
        let (prev, next) = (slots[i].prev, slots[i].next);
        if let Some(prev) = prev {
            slots[prev].next = next;
        } else {
            self.head = next;
        }
        if let Some(next) = next {
            slots[next].prev = prev;
        } else {
            self.tail = prev;
        }
        self.len -= 1;
    }
}

// A compressed binary trie of touched tile indices. Mesh slots fit in a
// nonnegative i32, so the high bit tags an internal fork. Each new distinct
// tile after the first adds exactly one fork. Branch bits strictly decrease,
// so a lookup walks at most 31 branches regardless of the total mesh size.
const FORK: u32 = 1 << 31;

struct Fork {
    bit: u32,
    children: [u32; 2],
}

pub(super) struct Touched {
    root: Option<u32>,
    forks: Vec<Fork>,
    pub(super) off_mesh: bool,
}

impl Touched {
    fn new(max_nodes: usize) -> Result<Self, Error> {
        Ok(Self {
            root: None,
            forks: reserved(max_nodes.saturating_sub(1))?,
            off_mesh: false,
        })
    }

    fn clear(&mut self) {
        self.root = None;
        self.forks.clear();
        self.off_mesh = false;
    }

    fn leaf(&self, mut i: u32, tile: u32) -> u32 {
        while i & FORK != 0 {
            let fork = &self.forks[(i ^ FORK) as usize];
            i = fork.children[usize::from(tile & fork.bit != 0)];
        }
        i
    }

    pub(super) fn contains(&self, tile: u32) -> bool {
        self.root.is_some_and(|root| self.leaf(root, tile) == tile)
    }

    fn insert(&mut self, tile: u32) {
        let Some(mut i) = self.root else {
            self.root = Some(tile);
            return;
        };
        let diff = self.leaf(i, tile) ^ tile;
        if diff == 0 {
            return;
        }
        let bit = 1 << (31 - diff.leading_zeros());
        let mut parent = None;
        while i & FORK != 0 {
            let at = (i ^ FORK) as usize;
            let fork = &self.forks[at];
            if fork.bit < bit {
                break;
            }
            let side = usize::from(tile & fork.bit != 0);
            parent = Some((at, side));
            i = fork.children[side];
        }
        let branch = FORK | self.forks.len() as u32;
        let children = if tile & bit == 0 {
            [tile, i]
        } else {
            [i, tile]
        };
        self.forks.push(Fork { bit, children });
        if let Some((at, side)) = parent {
            self.forks[at].children[side] = branch;
        } else {
            self.root = Some(branch);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn touched_tile_index_matches_sparse_and_dense_sets_without_growing() {
        let mut tiles = Touched::new(1024).unwrap();
        let capacity = tiles.forks.capacity();
        for mask in [u32::MAX >> 1, 1023, 0x4010_007f] {
            tiles.clear();
            let mut reference = alloc::collections::BTreeSet::new();
            for i in 0..1024_u32 {
                let key = i.wrapping_mul(0x9e37_79b9) & mask;
                assert_eq!(tiles.contains(key), reference.contains(&key));
                reference.insert(key);
                tiles.insert(key);
                tiles.insert(key);
                assert!(tiles.contains(key));
            }
            assert_eq!(tiles.forks.len(), reference.len() - 1);
            assert_eq!(tiles.forks.capacity(), capacity);
            for &key in &reference {
                for candidate in [key, key ^ 1, key ^ 0x4000_0000] {
                    assert_eq!(tiles.contains(candidate), reference.contains(&candidate));
                }
            }
        }
    }
}
