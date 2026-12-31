//! Allow ordinary routes to compete with precomputation without waiting
//! for it. Nothing here changes the pending or ready queue order.
use alloc::collections::VecDeque;

use super::super::{PathFrame, PathHandle, PathScheduler, Phase, Slot};
use super::*;
use crate::{Budget, Progress};

#[derive(Default)]
pub(in crate::detour::scheduler) struct Background {
    targets: Vec<Target>,
    queue: VecDeque<usize>,
    requests: Vec<Option<Request>>,
}

#[derive(Default)]
struct Target {
    generation: u64,
    builder: Option<GoalGuideBuilder>,
    // A private, empty Arc during preparation. Only a completed snapshot
    // can be cloned or returned to the user.
    table: Option<Arc<GoalGuide>>,
    error: Option<Error>,
}

struct Request {
    slot: usize,
    generation: u64,
    start: PolyRef,
    point: [f32; 3],
    price: f32,
    cursor: usize,
    best: Label,
}

impl PathScheduler {
    /// Enable background preparation for up to `count` destinations.
    /// Call once on an idle scheduler. This reserves destination slots,
    /// a rotation queue, and one optional subscription per path slot.
    /// Create a [`GoalGuideBuilder`] separately for each active destination.
    pub fn reserve_goal_slots(&mut self, count: usize) -> Result<(), Error> {
        if count == 0
            || !self.background.targets.is_empty()
            || self.pending() != 0
            || self.ready() != 0
        {
            return Err(Error::InvalidParameter(
                "goal slots already configured, zero, or scheduler busy",
            ));
        }
        let mut targets = reserved(count)?;
        targets.resize_with(count, Target::default);
        let mut queue = VecDeque::new();
        queue
            .try_reserve_exact(count)
            .map_err(|_| Error::AllocationFailed)?;
        let mut requests = reserved(self.capacity())?;
        requests.resize_with(self.capacity(), || None);
        self.background = Background {
            targets,
            queue,
            requests,
        };
        Ok(())
    }

    /// Start or replace a background build or refresh at a zero-based slot.
    /// Reserves a publication handle outside the frame loop. A replacement
    /// keeps the slot's place in the rotation. Existing A* searches cannot
    /// adopt a replacement, even at the same endpoint. Already adopted
    /// routes keep their own shared reference.
    pub fn prepare_goal(&mut self, slot: usize, builder: GoalGuideBuilder) -> Result<(), Error> {
        let t = self
            .background
            .targets
            .get_mut(slot)
            .ok_or(Error::InvalidRef)?;
        let generation = t.generation.checked_add(1).ok_or(Error::SizeOverflow)?;
        let table = builder.publication_slot();
        if t.builder.is_none() {
            self.background.queue.push_back(slot);
        }
        *t = Target {
            generation,
            builder: Some(builder),
            table: Some(table),
            error: None,
        };
        Ok(())
    }

    /// Cancel preparation or release a published table. Searching jobs
    /// continue ordinary sliced A*. Removing an active slot can examine the
    /// other queued destinations. It never scans path jobs.
    pub fn clear_goal(&mut self, slot: usize) -> Result<(), Error> {
        let t = self
            .background
            .targets
            .get_mut(slot)
            .ok_or(Error::InvalidRef)?;
        if t.builder.is_some() {
            self.background.queue.retain(|&i| i != slot);
        }
        *t = Target {
            generation: t.generation,
            ..Target::default()
        };
        Ok(())
    }

    /// Number of destination slots still building or refreshing.
    pub fn pending_goals(&self) -> usize {
        self.background.queue.len()
    }

    /// A completed table, `None` while building, or the preparation error.
    /// Empty and out-of-range slots return [`Error::InvalidRef`]. A previously
    /// published snapshot remains available after edits for
    /// [`GoalGuideBuilder::refresh`]. Check [`GoalGuide::is_current`] before
    /// treating it as current.
    pub fn prepared_goal(&self, slot: usize) -> Result<Option<&Arc<GoalGuide>>, Error> {
        let t = self.background.targets.get(slot).ok_or(Error::InvalidRef)?;
        if let Some(error) = &t.error {
            return Err(error.clone());
        }
        if t.builder.is_some() {
            return Ok(None);
        }
        t.table.as_ref().map(Some).ok_or(Error::InvalidRef)
    }

    /// Submit a path now, regardless of whether its destination table is
    /// ready. Matches and endpoint requirements follow [`Self::submit_to_goal`].
    /// An empty, failed, stale or mismatched slot uses ordinary sliced A*.
    /// An index outside the reserved slots returns [`Error::InvalidRef`].
    ///
    /// If preparation is running, ordinary A* starts on the first available
    /// turn. A still-searching job may adopt the matching guide during
    /// [`Self::advance_with_goals`]. A job already reconstructing its path
    /// finishes normally. Route costs can therefore follow either planner.
    /// Keep a stable filter and revision throughout each job.
    #[allow(clippy::too_many_arguments)]
    pub fn submit_to_goal_slot(
        &mut self,
        nav: &NavMesh,
        start: PolyRef,
        end: PolyRef,
        from: &[f32; 3],
        to: &[f32; 3],
        filter: &DefaultFilter,
        filter_revision: u64,
        slot: usize,
    ) -> Result<PathHandle, Error> {
        let target = self.background.targets.get(slot).ok_or(Error::InvalidRef)?;
        if target.builder.is_none() {
            if let Some(g) = target.table.clone() {
                return self.submit_to_goal(nav, start, end, from, to, filter, filter_revision, &g);
            }
        }
        validate_filter(filter)?;
        let price = checked_price(nav, start, filter)?;
        checked_price(nav, end, filter)?;
        let request = target
            .table
            .as_ref()
            .filter(|g| {
                start != end && end == g.end && *to == g.position && g.is_current(nav, filter)
            })
            .map(|_| Request {
                slot,
                generation: target.generation,
                start,
                point: *from,
                price,
                cursor: NONE,
                best: MISSING,
            });
        let handle = self.submit(nav, start, end, from, to, filter, filter_revision)?;
        self.background.requests[handle.index] = request;
        Ok(handle)
    }

    /// First advance paths up to `paths`, then rotate background builders
    /// within `preparation`. Both budgets may be zero. Unused units stay
    /// in their own budgets. Each builder gets at most 256 units before
    /// rotating, even when one call spans multiple rotations. A completed
    /// table becomes available for the next path turn.
    ///
    /// Each adoption turn checks one start exit, including a binary search
    /// on the first turn. [`PathFrame::goal_checks`] counts these path turns.
    /// If a table goes stale, goes away or cannot provide a full route that
    /// fits, the original frontier continues without a reset. After adoption
    /// any mesh edit invalidates the job, including through result retrieval.
    /// Ready results are never replaced.
    ///
    /// [`PathFrame::goal_steps`] counts separate builder work, including
    /// at least one unit per failed or already-completed builder. The last
    /// step also publishes the table and releases scratch storage. Work
    /// budgets are independent of elapsed time and allocator latency.
    pub fn advance_with_goals(
        &mut self,
        nav: &NavMesh,
        filter: &DefaultFilter,
        revision: u64,
        paths: &mut Budget,
        preparation: &mut Budget,
    ) -> PathFrame {
        let mut stats = self.advance_inner(nav, filter, revision, paths, Some(filter));
        self.background
            .advance(nav, filter, preparation, &mut stats);
        stats
    }
}

impl Background {
    pub(in crate::detour::scheduler) fn reserved_bytes(&self) -> usize {
        self.targets.capacity() * size_of::<Target>()
            + self.queue.capacity() * size_of::<usize>()
            + self.requests.capacity() * size_of::<Option<Request>>()
            + self
                .targets
                .iter()
                .filter_map(|t| t.builder.as_ref())
                .map(GoalGuideBuilder::reserved_bytes)
                .sum::<usize>()
    }

    pub(in crate::detour::scheduler) fn forget(&mut self, i: usize) {
        if let Some(r) = self.requests.get_mut(i) {
            *r = None;
        }
    }

    fn advance(
        &mut self,
        nav: &NavMesh,
        filter: &DefaultFilter,
        budget: &mut Budget,
        stats: &mut PathFrame,
    ) {
        while let Some(&slot) = self.queue.front() {
            if budget.remaining() == 0 {
                budget.spend(1);
                break;
            }
            self.queue.pop_front();
            let t = &mut self.targets[slot];
            let mut chunk = Budget::new(budget.remaining().min(256));
            let result = t.step(nav, filter, &mut chunk);
            let spent = chunk.used().max(1);
            budget.spend(spent);
            stats.goal_steps += spent;
            match result {
                Ok(Progress::Done) => stats.goals_prepared += 1,
                Ok(Progress::Exhausted) => self.queue.push_back(slot),
                Err(e) => {
                    t.error = Some(e);
                    t.builder = None;
                    t.table = None;
                    stats.goals_failed += 1;
                }
            }
        }
    }

    // Return None to use this very turn for ordinary A*. During an exit
    // scan the original query stays attached to its prior frontier.
    pub(in crate::detour::scheduler) fn try_route(
        &mut self,
        i: usize,
        job: &mut Slot,
        nav: &NavMesh,
        filter: &DefaultFilter,
        revision: u64,
        stats: &mut PathFrame,
    ) -> Option<Result<Phase, Error>> {
        if !matches!(job.phase, Phase::Search) {
            return None;
        }
        let entry = self.requests.get_mut(i)?;
        let request = entry.as_mut()?;
        let target = &self.targets[request.slot];
        if target.generation != request.generation || target.table.is_none() {
            *entry = None;
            return None;
        }
        if target.builder.is_some() {
            return None;
        }
        let table = target.table.as_ref()?;
        if !table.is_current(nav, filter) {
            *entry = None;
            return None;
        }
        if let Err(e) = job.query.validate(nav, revision, true, Some(&job.touched)) {
            return Some(Err(e));
        }
        stats.goal_checks += 1;
        if request.cursor == NONE {
            request.cursor = table.portals.partition_point(|p| p.from < request.start);
        }
        let k = request.cursor;
        if let Some(p) = table.portals.get(k).filter(|p| p.from == request.start) {
            request.best = request.best.min(p.via(&request.point, request.price, k));
            request.cursor += 1;
            if table
                .portals
                .get(k + 1)
                .is_some_and(|q| q.from == request.start)
            {
                return Some(Ok(Phase::Search));
            }
        }
        let route = Route::from_label(table, request.start, request.best, job.path.len());
        *entry = None;
        Some(Ok(if let Some(route) = route {
            stats.goal_adoptions += 1;
            job.strict_epoch = Some(nav.epoch());
            job.from = route.offset();
            Phase::Goal(route)
        } else {
            Phase::Search
        }))
    }
}

impl Target {
    fn step(
        &mut self,
        nav: &NavMesh,
        filter: &DefaultFilter,
        budget: &mut Budget,
    ) -> Result<Progress, Error> {
        let table = self.table.as_mut().ok_or(Error::Failed)?;
        if !table.is_current(nav, filter) {
            return Err(Error::MeshChanged);
        }
        let state = self
            .builder
            .as_mut()
            .ok_or(Error::Failed)?
            .advance(nav, budget)?;
        if state.is_done() {
            let builder = self.builder.take().ok_or(Error::Failed)?;
            *Arc::get_mut(table).ok_or(Error::Failed)? = builder.finish(nav)?;
        }
        Ok(state)
    }
}
