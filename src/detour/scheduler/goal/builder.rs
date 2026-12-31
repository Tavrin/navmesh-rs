//! Detached construction of a directed goal table.
use super::*;
use crate::detour::POLYTYPE_OFFMESH_CONNECTION;
use crate::{Budget, Progress};

/// Spread [`GoalGuide`] construction or refresh across frames.
///
/// Reserve storage once with [`Self::new`] or [`Self::refresh`]. Call
/// [`Self::advance`] with a fresh or shared budget until it returns
/// [`Progress::Done`], then [`Self::finish`]. Drop the builder to cancel.
/// A mesh edit invalidates all work. The filter is copied at creation.
///
/// Each unit pays for one slot or empty page, polygon, link, portal,
/// suffix stack operation, sort sift, queue pop, edge relaxation or
/// phase transition. A unit may include a binary search or heap operation
/// logarithmic in the link capacity. Managed link filters also check
/// their two endpoints. The budget counts work units. No unit allocates,
/// sorts a complete array, walks an entire route or scans all polygon exits.
///
/// Allocation in the constructors and releasing scratch space on finish or
/// drop are outside the budget. The finished table retains the reserved
/// portal capacity. Eager [`GoalGuide::new`] remains useful for batch jobs.
pub struct GoalGuideBuilder {
    guide: GoalGuide,
    old: Option<Arc<GoalGuide>>,
    limit: usize,
    step: Step,
    open: Heap,
    incoming: Vec<usize>,
    mapped: Vec<usize>,
    stack: Vec<usize>,
}

#[derive(Clone, Copy)]
enum Step {
    Slot(usize),
    Poly(usize, usize),
    Link(usize, usize, u32),
    Sort(Sort),
    Compact(usize, usize),
    Reprice,
    Map(usize),
    Trace(usize, usize),
    Unwind(usize, bool),
    Seed(usize),
    Exit(usize, usize, Label),
    OrderIncoming(Sort),
    Pop,
    Relax(usize, usize),
    Verify(usize),
    Reset(usize),
    Done,
    Failed,
}

impl GoalGuideBuilder {
    /// Start a new guide. `max_links` bounds passable directed links before
    /// duplicate removal. An isolated goal needs zero links. An undersized
    /// reservation returns [`Error::LimitExceeded`] during discovery.
    pub fn new(
        nav: &NavMesh,
        end: PolyRef,
        position: &[f32; 3],
        filter: &DefaultFilter,
        max_links: usize,
    ) -> Result<Self, Error> {
        Self::start(
            GoalGuide::snapshot(nav, end, position, filter)?,
            None,
            max_links,
            Step::Slot(0),
        )
    }

    /// Start the equivalent of [`GoalGuide::refresh`] with a new link limit.
    /// Geometry reuse for a price-only edit requires only `previous.portals()`
    /// slots. Other edits require the same capacity as [`Self::new`].
    /// Reserves two extra indices per previous portal for suffix validation.
    pub fn refresh(
        nav: &NavMesh,
        previous: Arc<GoalGuide>,
        filter: &DefaultFilter,
        max_links: usize,
    ) -> Result<Self, Error> {
        if !Arc::ptr_eq(&previous.owner, nav.report_identity()) {
            return Err(Error::MeshChanged);
        }
        let guide = GoalGuide::snapshot(nav, previous.end, &previous.position, filter)?;
        let step = if previous.can_reprice(nav, filter) {
            if previous.portals.len() > max_links {
                return Err(Error::LimitExceeded);
            }
            Step::Reprice
        } else {
            Step::Slot(0)
        };
        Self::start(guide, Some(previous), max_links, step)
    }

    fn start(
        mut guide: GoalGuide,
        old: Option<Arc<GoalGuide>>,
        limit: usize,
        step: Step,
    ) -> Result<Self, Error> {
        guide.portals = reserved(limit)?;
        let count = old.as_deref().map_or(0, GoalGuide::portals);
        Ok(Self {
            guide,
            old,
            limit,
            step,
            open: Heap {
                ids: reserved(limit)?,
                positions: reserved(limit)?,
            },
            incoming: reserved(limit)?,
            mapped: reserved(count)?,
            stack: reserved(count)?,
        })
    }

    // Reserve the Arc at admission so publication costs a move. Its
    // unpopulated table stays private until the builder finishes.
    pub(super) fn publication_slot(&self) -> Arc<GoalGuide> {
        Arc::new(GoalGuide {
            owner: self.guide.owner.clone(),
            filter: self.guide.filter.clone(),
            portals: Vec::new(),
            ..self.guide
        })
    }

    /// Heap capacity in bytes, including the table under construction and
    /// all work arrays. Excludes the shared previous guide and mesh.
    pub fn reserved_bytes(&self) -> usize {
        self.guide.table_bytes()
            + (self.open.ids.capacity()
                + self.open.positions.capacity()
                + self.incoming.capacity()
                + self.mapped.capacity()
                + self.stack.capacity())
                * size_of::<usize>()
    }

    /// Advance within the remaining budget. A changed mesh instance or
    /// revision returns [`Error::MeshChanged`] before spending anything.
    /// Discard the builder on error and retry from a new snapshot.
    pub fn advance(&mut self, nav: &NavMesh, budget: &mut Budget) -> Result<Progress, Error> {
        if !self.guide.same_mesh(nav) {
            return Err(Error::MeshChanged);
        }
        if matches!(self.step, Step::Failed) {
            return Err(Error::Failed);
        }
        while !matches!(self.step, Step::Done) {
            if !budget.spend(1) {
                return Ok(Progress::Exhausted);
            }
            let step = core::mem::replace(&mut self.step, Step::Failed);
            self.step = self.turn(nav, step)?;
        }
        Ok(Progress::Done)
    }

    /// Move a completed snapshot out without copying. Checks the mesh again.
    /// An incomplete or failed builder cannot publish a table.
    pub fn finish(self, nav: &NavMesh) -> Result<GoalGuide, Error> {
        if !self.guide.same_mesh(nav) {
            return Err(Error::MeshChanged);
        }
        if !matches!(self.step, Step::Done) {
            return Err(Error::InvalidParameter("unfinished goal guide"));
        }
        Ok(self.guide)
    }

    fn turn(&mut self, nav: &NavMesh, step: Step) -> Result<Step, Error> {
        use Step::*;
        let portals = &mut self.guide.portals;
        let filter = &self.guide.filter;
        Ok(match step {
            Slot(s) if s >= nav.max_tiles() as usize => Sort(self::Sort::new(portals.len())),
            Slot(s) if nav.tile(s).is_some() => Poly(s, 0),
            Slot(s) => Slot(nav.next_slot_candidate(s)),
            Poly(s, i) => {
                let t = nav.tile(s).ok_or(Error::InvalidRef)?;
                let Some(p) = t.polys.get(i) else {
                    return Ok(Slot(s + 1));
                };
                let from = nav.tile_ref(s) | i as PolyRef;
                if NavMeshQuery::passes_on(nav, (from, t, p), filter) {
                    Link(s, i, p.first_link)
                } else {
                    Poly(s, i + 1)
                }
            }
            Link(s, i, NULL_LINK) => Poly(s, i + 1),
            Link(s, i, id) => {
                let edge = nav.tile(s).ok_or(Error::InvalidRef)?.links[id as usize];
                let next = Link(s, i, edge.next);
                let from = nav.tile_ref(s) | i as PolyRef;
                let to = edge.r#ref;
                if to == 0 || from == to {
                    return Ok(next);
                }
                let (t, p) = nav.tile_and_poly_by_ref(to)?;
                if NavMeshQuery::passes_on(nav, (to, t, p), filter) {
                    if portals.len() >= self.limit {
                        return Err(Error::LimitExceeded);
                    }
                    // Temporary ordinal and edge index until compaction. The
                    // first source edge wins, exactly as in corridor_cost.
                    portals.push(Portal {
                        from,
                        to,
                        price: filter.area_cost[p.area() as usize],
                        point: [0.; 3],
                        label: Label {
                            hops: portals.len(),
                            next: id as usize,
                            ..MISSING
                        },
                    });
                }
                next
            }
            Sort(mut order) => {
                if order.sift(portals, |p| (p.key(), p.label.hops)) {
                    Compact(0, 0)
                } else {
                    Sort(order)
                }
            }
            Compact(i, len) if i == portals.len() => {
                portals.truncate(len);
                if self.old.is_some() { Map(0) } else { Seed(0) }
            }
            Compact(i, len) => {
                if len > 0 && portals[len - 1].key() == portals[i].key() {
                    return Ok(Compact(i + 1, len));
                }
                portals[i].point = portal_point(nav, portals, i, len)?;
                portals[i].label = MISSING;
                portals.swap(len, i);
                Compact(i + 1, len + 1)
            }
            Reprice => {
                let old = self.old.as_ref().ok_or(Error::Failed)?;
                let Some(p) = old.portals.get(portals.len()) else {
                    return Ok(Map(0));
                };
                let (_, poly) = nav.tile_and_poly_by_ref(p.to)?;
                portals.push(Portal {
                    price: filter.area_cost[poly.area() as usize],
                    label: MISSING,
                    ..*p
                });
                Reprice
            }
            // Merge old and new sorted lists, then retain only complete,
            // unchanged suffixes. Charge each descent and return separately.
            Map(j) => {
                let old = self.old.as_ref().ok_or(Error::Failed)?;
                let Some(prior) = old.portals.get(self.mapped.len()) else {
                    return Ok(Trace(0, 0));
                };
                if portals.get(j).is_some_and(|p| p.key() < prior.key()) {
                    Map(j + 1)
                } else {
                    self.mapped
                        .push(if portals.get(j).is_some_and(|p| prior.unchanged(p)) {
                            j
                        } else {
                            NONE
                        });
                    Map(j)
                }
            }
            Trace(i, _) if i == self.mapped.len() => Seed(0),
            Trace(i, k) => {
                if k != NONE && self.mapped[k] != NONE && portals[self.mapped[k]].label == MISSING {
                    self.stack.push(k);
                    let old = self.old.as_ref().ok_or(Error::Failed)?;
                    Trace(i, old.portals[k].label.next)
                } else {
                    Unwind(i, k == NONE || self.mapped[k] != NONE)
                }
            }
            Unwind(i, valid) => {
                let Some(at) = self.stack.pop() else {
                    return Ok(Trace(i + 1, i + 1));
                };
                if valid {
                    let old = self.old.as_ref().ok_or(Error::Failed)?;
                    let mut label = old.portals[at].label;
                    if label.next != NONE {
                        label.next = self.mapped[label.next];
                    }
                    portals[self.mapped[at]].label = label;
                    self.guide.reused += 1;
                } else {
                    self.mapped[at] = NONE;
                }
                Unwind(i, valid)
            }
            Seed(i) if i == portals.len() => {
                if self.open.is_empty() {
                    Verify(0)
                } else {
                    OrderIncoming(self::Sort::new(i))
                }
            }
            Seed(i) => {
                if i == self.open.positions.len() {
                    self.open.positions.push(NONE);
                    self.incoming.push(i);
                }
                let p = &portals[i];
                if p.label == MISSING {
                    if p.to == self.guide.end {
                        let label = p.terminal(&self.guide.position)?;
                        self.open.improve(portals, i, label);
                    } else if self.guide.reused != 0 {
                        let j = portals.partition_point(|q| q.from < p.to);
                        return Ok(Exit(i, j, MISSING));
                    }
                }
                Seed(i + 1)
            }
            Exit(i, j, best) => {
                let p = &portals[i];
                if let Some(q) = portals.get(j).filter(|q| q.from == p.to) {
                    let next = if q.to == p.from {
                        best
                    } else {
                        best.min(q.via(&p.point, p.price, j))
                    };
                    Exit(i, j + 1, next)
                } else {
                    self.open.improve(portals, i, best);
                    Seed(i + 1)
                }
            }
            OrderIncoming(mut order) => {
                if order.sift(&mut self.incoming, |&i| portals[i].to) {
                    Pop
                } else {
                    OrderIncoming(order)
                }
            }
            Pop => {
                let Some(i) = self.open.pop(portals) else {
                    return Ok(Verify(0));
                };
                self.guide.expanded += 1;
                let at = portals[i].from;
                if at == self.guide.end {
                    Pop
                } else {
                    Relax(i, self.incoming.partition_point(|&j| portals[j].to < at))
                }
            }
            Relax(i, k) => {
                let Some(&j) = self.incoming.get(k) else {
                    return Ok(Pop);
                };
                let before = &portals[j];
                if before.to != portals[i].from {
                    return Ok(Pop);
                }
                if before.from != portals[i].to {
                    let candidate = portals[i].via(&before.point, before.price, i);
                    self.open.improve(portals, j, candidate);
                }
                Relax(i, k + 1)
            }
            // As in the eager refresh, recover from a changed suffix whose
            // cost difference rounded away at a predecessor. The second pass
            // reuses the already reserved arrays and spends the same budget.
            Verify(i) => {
                let Some(p) = portals.get(i) else {
                    return Ok(Done);
                };
                let label = p.label;
                if label.next == NONE
                    || label.hops.checked_sub(1) == Some(portals[label.next].label.hops)
                {
                    Verify(i + 1)
                } else if self.guide.reused != 0 {
                    self.guide.reused = 0;
                    Reset(0)
                } else {
                    return Err(Error::Failed);
                }
            }
            Reset(i) if i == portals.len() => Seed(0),
            Reset(i) => {
                portals[i].label = MISSING;
                Reset(i + 1)
            }
            Done | Failed => return Err(Error::Failed),
        })
    }
}

// A crossing into an off-mesh polygon gets its coordinates from the
// reciprocal link. A global connection can have many landing layers. Look
// up the reciprocal in the sorted portals instead of scanning those layers.
fn portal_point(
    nav: &NavMesh,
    portals: &[Portal],
    i: usize,
    len: usize,
) -> Result<[f32; 3], Error> {
    let p = &portals[i];
    let (ft, fp) = nav.tile_and_poly_by_ref(p.from)?;
    let (tt, tp) = nav.tile_and_poly_by_ref(p.to)?;
    let (a, b) = if fp.poly_type() != POLYTYPE_OFFMESH_CONNECTION
        && tp.poly_type() == POLYTYPE_OFFMESH_CONNECTION
    {
        let reverse = (p.to, p.from);
        if p.to < p.from {
            // The compacted prefix already contains this endpoint.
            let at = portals[..len]
                .binary_search_by_key(&reverse, Portal::key)
                .map_err(|_| Error::InvalidRef)?;
            return Ok(portals[at].point);
        }
        // Unprocessed links retain their source edge ids. Pick the first
        // occurrence in original adjacency order, including for duplicates.
        let rest = &portals[i + 1..];
        let at = rest.partition_point(|q| q.key() < reverse);
        let q = rest
            .get(at)
            .filter(|q| q.key() == reverse)
            .ok_or(Error::InvalidRef)?;
        NavMeshQuery::points_for_link((p.to, tt, tp), tt.links[q.label.next])
    } else {
        NavMeshQuery::points_for_link((p.from, ft, fp), ft.links[p.label.next])
    }
    .ok_or(Error::InvalidRef)?;
    let point = core::array::from_fn(|k| (a[k] + b[k]) * 0.5);
    if !visfinite(&point) {
        return Err(Error::InvalidRef);
    }
    Ok(point)
}

// In-place ascending heapsort. One call builds or removes one heap root.
// This avoids both an unbudgeted sort and a second copy of the portal array.
#[derive(Clone, Copy)]
struct Sort {
    build: usize,
    remaining: usize,
}

impl Sort {
    fn new(n: usize) -> Self {
        Self {
            build: n / 2,
            remaining: n,
        }
    }
    fn sift<T, K: Ord>(&mut self, items: &mut [T], key: impl Fn(&T) -> K) -> bool {
        let mut i = if self.build > 0 {
            self.build -= 1;
            self.build
        } else if self.remaining > 1 {
            self.remaining -= 1;
            items.swap(0, self.remaining);
            0
        } else {
            return true;
        };
        while i < self.remaining / 2 {
            let mut k = 2 * i + 1;
            if k + 1 < self.remaining && key(&items[k]) < key(&items[k + 1]) {
                k += 1;
            }
            if key(&items[i]) >= key(&items[k]) {
                break;
            }
            items.swap(i, k);
            i = k;
        }
        false
    }
}
