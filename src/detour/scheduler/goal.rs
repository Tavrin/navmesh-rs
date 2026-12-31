//! Shared reverse shortest paths for agents with the same destination.

use alloc::{sync::Arc, vec::Vec};

use super::{Error, NavMesh, PolyRef, reserved};
use crate::detour::{
    DefaultFilter, NULL_LINK, NavMeshQuery,
    math::{vdist, visfinite},
};

mod background;
pub(super) use background::Background;
mod builder;
pub use builder::GoalGuideBuilder;

const NONE: usize = usize::MAX;

// Keep different entrances to the same polygon separate. The cost of
// reaching a particular exit depends on which entrance the agent used.
struct Portal {
    from: PolyRef,
    to: PolyRef,
    point: [f32; 3],
    price: f32,
    label: Label,
}

// Nonnegative finite f64s order by their bits. Sum f32 segment prices in
// f64, prefer fewer portals for equal costs, then the lower sorted exit.
// Even at a zero-length transition the hop count decreases on extraction.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct Label {
    cost: u64,
    hops: usize,
    next: usize,
}

const MISSING: Label = Label {
    cost: u64::MAX,
    hops: NONE,
    next: NONE,
};

impl Portal {
    fn key(&self) -> (PolyRef, PolyRef) {
        (self.from, self.to)
    }

    fn unchanged(&self, current: &Self) -> bool {
        self.label != MISSING
            && self.key() == current.key()
            && self.point == current.point
            && self.price == current.price
    }

    fn terminal(&self, position: &[f32; 3]) -> Result<Label, Error> {
        let cost = vdist(&self.point, position) * self.price;
        if !cost.is_finite() {
            return Err(Error::InvalidParameter("goal segment cost"));
        }
        Ok(Label {
            cost: f64::from(cost).to_bits(),
            hops: 1,
            next: NONE,
        })
    }

    fn via(&self, point: &[f32; 3], price: f32, index: usize) -> Label {
        if self.label == MISSING {
            return MISSING;
        }
        let cost = f64::from(vdist(point, &self.point) * price) + f64::from_bits(self.label.cost);
        if cost.is_finite() {
            Label {
                cost: cost.to_bits(),
                hops: self.label.hops + 1,
                next: index,
            }
        } else {
            MISSING
        }
    }
}

/// A shared destination for [`super::PathScheduler::submit_to_goal`].
///
/// Builds reverse shortest paths over **directed portal midpoints** on the
/// resident mesh. Each transition uses the area price of the polygon being
/// traversed, including the final segment to the exact goal position. A
/// separate label per incoming portal preserves the alternatives at a junction.
/// The search ends on first entering the goal polygon and skips immediate
/// U-turns. Costs describe this discrete model, before steering.
///
/// Build outside the frame loop or spread preparation over multiple frames
/// with [`GoalGuideBuilder`]. Share an `Arc<GoalGuide>`. A snapshot
/// includes the entire [`DefaultFilter`]. To discover newly opened shortcuts
/// and reprice old routes after an edit, call [`Self::refresh`]. The original
/// snapshot is never modified.
pub struct GoalGuide {
    owner: Arc<()>,
    epoch: u64,
    change: u64,
    config: u64,
    end: PolyRef,
    position: [f32; 3],
    filter: DefaultFilter,
    portals: Vec<Portal>,
    reused: usize,
    expanded: usize,
}

impl GoalGuide {
    /// Build a table to a passable resident polygon. Every area price must be
    /// finite and positive. Values below one are supported. Construction
    /// enumerates live links and runs a reverse Dijkstra search. Temporary
    /// storage includes one sorted incoming index, one heap entry and one
    /// heap position per portal. Repeated improvements update entries in place.
    pub fn new(
        nav: &NavMesh,
        end: PolyRef,
        position: &[f32; 3],
        filter: &DefaultFilter,
    ) -> Result<Self, Error> {
        Self::build(nav, end, position, filter, None)
    }

    /// Build a new snapshot for the same endpoint. Rescan resident portals,
    /// retain complete unchanged suffixes and propagate changed distances
    /// through their predecessors. Both increases and decreases are handled,
    /// including new links that improve a still traversable route. If cost
    /// rounding masks a change in route length, the refresh recomputes labels
    /// on the new portal list before returning the snapshot.
    ///
    /// A price-only refresh reuses the portal geometry. Mesh or pass-rule
    /// edits still require collecting and sorting all live portals. Allow
    /// memory for both snapshots. If the destination reference has retired,
    /// resolve it again and call [`Self::new`].
    pub fn refresh(&self, nav: &NavMesh, filter: &DefaultFilter) -> Result<Self, Error> {
        if !Arc::ptr_eq(&self.owner, nav.report_identity()) {
            return Err(Error::MeshChanged);
        }
        Self::build(nav, self.end, &self.position, filter, Some(self))
    }

    /// Does this snapshot match the mesh instance, revisions and filter?
    pub fn is_current(&self, nav: &NavMesh, filter: &DefaultFilter) -> bool {
        self.same_mesh(nav) && &self.filter == filter
    }

    fn same_mesh(&self, nav: &NavMesh) -> bool {
        Arc::ptr_eq(&self.owner, nav.report_identity())
            && self.epoch == nav.epoch()
            && self.change == nav.change_epoch()
            && self.config == nav.query_config
    }

    /// Number of passable directed portals, including unreachable ones.
    pub fn portals(&self) -> usize {
        self.portals.len()
    }

    /// Unchanged shortest-path suffixes used to seed the latest refresh.
    /// A cheaper new path can supersede them during propagation. Returns
    /// zero if rounding forced a fresh propagation without retained labels.
    pub fn reused(&self) -> usize {
        self.reused
    }

    /// Portal labels expanded from the heap during this build or refresh.
    /// Includes both passes if a refresh had to recompute the labels.
    /// Excludes scanning, sorting and checking previous suffixes.
    pub fn expansions(&self) -> usize {
        self.expanded
    }

    /// Heap storage reserved for the completed table, excluding the handle.
    pub fn table_bytes(&self) -> usize {
        self.portals.capacity() * size_of::<Portal>()
    }

    fn can_reprice(&self, nav: &NavMesh, filter: &DefaultFilter) -> bool {
        self.same_mesh(nav)
            && self.filter.include_flags == filter.include_flags
            && self.filter.exclude_flags == filter.exclude_flags
    }

    fn snapshot(
        nav: &NavMesh,
        end: PolyRef,
        position: &[f32; 3],
        filter: &DefaultFilter,
    ) -> Result<Self, Error> {
        validate_filter(filter)?;
        if !visfinite(position) {
            return Err(Error::InvalidParameter("goal position"));
        }
        checked_price(nav, end, filter)?;
        Ok(Self {
            owner: nav.report_identity().clone(),
            epoch: nav.epoch(),
            change: nav.change_epoch(),
            config: nav.query_config,
            end,
            position: *position,
            filter: filter.clone(),
            portals: Vec::new(),
            reused: 0,
            expanded: 0,
        })
    }

    fn build(
        nav: &NavMesh,
        end: PolyRef,
        position: &[f32; 3],
        filter: &DefaultFilter,
        previous: Option<&Self>,
    ) -> Result<Self, Error> {
        let mut guide = Self::snapshot(nav, end, position, filter)?;
        // A price-only edit preserves both connectivity and directed midpoints.
        // Changes to either mask can also affect managed link landings.
        guide.portals = if let Some(old) = previous.filter(|old| old.can_reprice(nav, filter)) {
            let mut portals = reserved(old.portals.len())?;
            for p in &old.portals {
                let (_, poly) = nav.tile_and_poly_by_ref(p.to)?;
                portals.push(Portal {
                    price: filter.area_cost[poly.area() as usize],
                    label: MISSING,
                    ..*p
                });
            }
            portals
        } else {
            collect(nav, filter)?
        };
        if let Some(old) = previous {
            guide.retain_suffixes(old)?;
        }
        guide.propagate()?;
        // A cheaper suffix can contain more hops. Adding a large segment
        // price can round the two totals to the same f64, so the predecessor
        // keeps its old, shorter length while its successor has changed.
        // Never expose that mismatch to admission or fixed-size emission.
        // Recompute on the same geometry after dropping the first heap.
        if guide.reused != 0 && guide.expanded != 0 && !guide.lengths_match() {
            for portal in &mut guide.portals {
                portal.label = MISSING;
            }
            guide.reused = 0;
            guide.propagate()?;
        }
        debug_assert!(guide.lengths_match());
        Ok(guide)
    }

    // The local invariant certifies every complete chain without walking
    // any suffix twice. Missing labels and terminal portals have no next hop.
    fn lengths_match(&self) -> bool {
        self.portals.iter().all(|portal| {
            let label = portal.label;
            label.next == NONE
                || label.hops.checked_sub(1) == Some(self.portals[label.next].label.hops)
        })
    }

    // Merge the two sorted lists. A matching ref alone cannot prove that
    // the same-salt reload kept its geometry or area price.
    fn retain_suffixes(&mut self, old: &Self) -> Result<(), Error> {
        let mut mapped = reserved(old.portals.len())?;
        let mut j = 0;
        for prior in &old.portals {
            while j < self.portals.len() && self.portals[j].key() < prior.key() {
                j += 1;
            }
            mapped.push(if self.portals.get(j).is_some_and(|p| prior.unchanged(p)) {
                j
            } else {
                NONE
            });
        }

        // Old successors form a forest rooted at goal entrances. Walk each
        // unresolved chain once, caching validity (including negative results).
        let mut stack = reserved(old.portals.len())?;
        for i in 0..mapped.len() {
            let mut k = i;
            while k != NONE && mapped[k] != NONE && self.portals[mapped[k]].label == MISSING {
                stack.push(k);
                k = old.portals[k].label.next;
            }
            let valid = k == NONE || mapped[k] != NONE;
            while let Some(at) = stack.pop() {
                if valid {
                    let mut label = old.portals[at].label;
                    if label.next != NONE {
                        label.next = mapped[label.next];
                    }
                    self.portals[mapped[at]].label = label;
                    self.reused += 1;
                } else {
                    mapped[at] = NONE;
                }
            }
        }
        Ok(())
    }

    fn outgoing(&self, from: PolyRef, point: &[f32; 3], price: f32, previous: PolyRef) -> Label {
        let start = self.portals.partition_point(|p| p.from < from);
        self.portals[start..]
            .iter()
            .take_while(|p| p.from == from)
            .enumerate()
            .filter(|(_, p)| p.to != previous)
            .map(|(i, p)| p.via(point, price, start + i))
            .min()
            .unwrap_or(MISSING)
    }

    fn propagate(&mut self) -> Result<(), Error> {
        let mut open = Heap::new(self.portals.len())?;
        // On refresh, any new or improved route must cross a changed
        // portal. Seed these labels with the best available suffix. The
        // heap then propagates improvements even into retained labels.
        for i in 0..self.portals.len() {
            let p = &self.portals[i];
            if p.label != MISSING {
                continue;
            }
            let candidate = if p.to == self.end {
                p.terminal(&self.position)?
            } else if self.reused > 0 {
                self.outgoing(p.to, &p.point, p.price, p.from)
            } else {
                continue;
            };
            open.improve(&mut self.portals, i, candidate);
        }
        if open.is_empty() {
            return Ok(());
        }
        let mut incoming = reserved(self.portals.len())?;
        incoming.extend(0..self.portals.len());
        incoming.sort_unstable_by_key(|&i| self.portals[i].to);
        while let Some(i) = open.pop(&self.portals) {
            let p = &self.portals[i];
            self.expanded += 1;
            let at = p.from;
            if at == self.end {
                continue;
            }
            let start = incoming.partition_point(|&j| self.portals[j].to < at);
            for &j in &incoming[start..] {
                let before = &self.portals[j];
                if before.to != at {
                    break;
                }
                if before.from == self.portals[i].to {
                    continue;
                }
                let candidate = self.portals[i].via(&before.point, before.price, i);
                open.improve(&mut self.portals, j, candidate);
            }
        }
        Ok(())
    }
}

// Decrease-key heap. Each portal has at most one queue entry, independent
// of the number of alternative exits or improvements during a refresh.
struct Heap {
    ids: Vec<usize>,
    positions: Vec<usize>,
}

impl Heap {
    fn new(len: usize) -> Result<Self, Error> {
        let mut positions = reserved(len)?;
        positions.resize(len, NONE);
        Ok(Self {
            ids: reserved(len)?,
            positions,
        })
    }

    fn is_empty(&self) -> bool {
        self.ids.is_empty()
    }

    fn key(&self, portals: &[Portal], at: usize) -> (u64, usize, usize) {
        let i = self.ids[at];
        let label = portals[i].label;
        (label.cost, label.hops, i)
    }

    fn swap(&mut self, a: usize, b: usize) {
        self.ids.swap(a, b);
        self.positions[self.ids[a]] = a;
        self.positions[self.ids[b]] = b;
    }

    fn improve(&mut self, portals: &mut [Portal], i: usize, best: Label) {
        let old = portals[i].label;
        if best >= old {
            return;
        }
        portals[i].label = best;
        if (best.cost, best.hops) == (old.cost, old.hops) {
            return; // tie break on exit alone does not affect predecessors
        }
        let mut at = self.positions[i];
        if at == NONE {
            at = self.ids.len();
            self.positions[i] = at;
            self.ids.push(i);
        }
        while at > 0 {
            let parent = (at - 1) / 2;
            if self.key(portals, at) >= self.key(portals, parent) {
                break;
            }
            self.swap(at, parent);
            at = parent;
        }
    }

    fn pop(&mut self, portals: &[Portal]) -> Option<usize> {
        if self.is_empty() {
            return None;
        }
        let i = self.ids.swap_remove(0);
        self.positions[i] = NONE;
        if let Some(&first) = self.ids.first() {
            self.positions[first] = 0;
        }
        let mut at = 0;
        while 2 * at + 1 < self.ids.len() {
            let mut child = 2 * at + 1;
            if child + 1 < self.ids.len() && self.key(portals, child + 1) < self.key(portals, child)
            {
                child += 1;
            }
            if self.key(portals, at) <= self.key(portals, child) {
                break;
            }
            self.swap(at, child);
            at = child;
        }
        Some(i)
    }
}

fn collect(nav: &NavMesh, filter: &DefaultFilter) -> Result<Vec<Portal>, Error> {
    let query = NavMeshQuery::new(nav, 8)?;
    let mut portals = Vec::new();
    for slot in nav.allocated_slots() {
        let Some(tile) = nav.tile(slot) else { continue };
        let base = nav.tile_ref(slot);
        for (i, poly) in tile.polys.iter().enumerate() {
            let from = base | i as PolyRef;
            if !query.passes_filter((from, tile, poly), filter) {
                continue;
            }
            let mut link = poly.first_link;
            while link != NULL_LINK {
                let edge = tile.links[link as usize];
                link = edge.next;
                let to = edge.r#ref;
                if to == 0 || from == to {
                    continue;
                }
                let (t, p) = nav.tile_and_poly_by_ref(to)?;
                if !query.passes_filter((to, t, p), filter) {
                    continue;
                }
                let point = query
                    .edge_mid_point_tp((from, tile, poly), (to, t, p))
                    .filter(|v| visfinite(v))
                    .ok_or(Error::InvalidRef)?;
                portals
                    .try_reserve(1)
                    .map_err(|_| Error::AllocationFailed)?;
                portals.push(Portal {
                    from,
                    to,
                    point,
                    price: filter.area_cost[p.area() as usize],
                    label: MISSING,
                });
            }
        }
    }
    portals.sort_unstable_by_key(Portal::key);
    // corridor_cost resolves duplicate links by the same first matching edge.
    portals.dedup_by_key(|p| p.key());
    Ok(portals)
}

fn validate_filter(filter: &DefaultFilter) -> Result<(), Error> {
    if filter.area_cost.iter().any(|&v| !(v > 0. && v.is_finite())) {
        return Err(Error::InvalidParameter("goal guide area cost"));
    }
    Ok(())
}

fn checked_price(nav: &NavMesh, r: PolyRef, filter: &DefaultFilter) -> Result<f32, Error> {
    let (t, p) = nav.tile_and_poly_by_ref(r)?;
    if !NavMeshQuery::passes_on(nav, (r, t, p), filter) {
        return Err(Error::InvalidRef);
    }
    Ok(filter.area_cost[p.area() as usize])
}

pub(super) struct Route {
    guide: Arc<GoalGuide>,
    next: usize,
    offset: usize,
    current: PolyRef,
}

impl Route {
    #[allow(clippy::too_many_arguments)]
    pub(super) fn select(
        guide: &Arc<GoalGuide>,
        nav: &NavMesh,
        start: PolyRef,
        end: PolyRef,
        from: &[f32; 3],
        to: &[f32; 3],
        filter: &DefaultFilter,
        capacity: usize,
    ) -> Result<Option<Self>, Error> {
        validate_filter(filter)?;
        let price = checked_price(nav, start, filter)?;
        checked_price(nav, end, filter)?;
        if start == end
            || guide.end != end
            || guide.position != *to
            || !guide.is_current(nav, filter)
        {
            return Ok(None);
        }
        let label = guide.outgoing(start, from, price, 0);
        Ok(Self::from_label(guide, start, label, capacity))
    }

    fn from_label(
        guide: &Arc<GoalGuide>,
        start: PolyRef,
        label: Label,
        capacity: usize,
    ) -> Option<Self> {
        if label == MISSING || label.hops > capacity {
            return None;
        }
        Some(Self {
            guide: guide.clone(),
            next: label.next,
            offset: capacity - label.hops,
            current: start,
        })
    }

    pub(super) fn offset(&self) -> usize {
        self.offset
    }

    pub(super) fn emit(&mut self, path: &mut [PolyRef]) -> Result<bool, Error> {
        *path.get_mut(self.offset).ok_or(Error::Failed)? = self.current;
        self.offset += 1;
        if self.next == NONE {
            return if self.offset == path.len() && self.current == self.guide.end {
                Ok(true)
            } else {
                Err(Error::Failed)
            };
        }
        let p = self.guide.portals.get(self.next).ok_or(Error::Failed)?;
        self.next = p.label.next;
        self.current = p.to;
        Ok(false)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cheaper_alternatives_do_not_grow_the_portal_queue() -> Result<(), Error> {
        let mut portals: Vec<_> = (0..100)
            .map(|_| Portal {
                from: 1,
                to: 2,
                point: [0.; 3],
                price: 1.,
                label: MISSING,
            })
            .collect();
        let mut heap = Heap::new(portals.len())?;
        let capacity = heap.ids.capacity();
        for pass in (0..8).rev() {
            for i in 0..portals.len() {
                let cost = (pass * 100 + (i * 37) % 100) as u64;
                heap.improve(
                    &mut portals,
                    i,
                    Label {
                        cost,
                        hops: 2,
                        next: 1,
                    },
                );
            }
            assert_eq!(heap.ids.len(), portals.len());
            assert_eq!(heap.ids.capacity(), capacity);
        }
        for cost in 0..100 {
            let id = heap.pop(&portals).ok_or(Error::Failed)?;
            assert_eq!(portals[id].label.cost, cost);
        }
        assert!(heap.pop(&portals).is_none());
        Ok(())
    }
}
