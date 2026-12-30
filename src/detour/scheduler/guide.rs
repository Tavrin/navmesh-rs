//! Shared tile-hop distances for optional A* priority hints.

use alloc::{sync::Arc, vec::Vec};

use super::{Error, NavMesh, PolyRef, QueryFilter, reserved};
use crate::detour::{NULL_LINK, TileRef};

const LANDMARKS: usize = 8;
const UNKNOWN: u32 = u32::MAX;

struct Row {
    slot: u32,
    hops: [u32; LANDMARKS],
}

/// A shared, immutable tile distance table for [`super::PathScheduler::submit_guided`].
///
/// Each landmark starts a breadth-first search of the resident directed tile
/// graph, ignoring filter rules and connectivity within a tile. The largest
/// positive difference between goal and current distances from a landmark
/// estimates remaining tile crossings. This can account for walls and
/// detours invisible to a straight-line estimate. The table only changes the
/// order in which the search explores polygons.
///
/// Build once outside the frame loop and share an `Arc<RouteGuide>` between
/// jobs. The table scales with resident tiles, including layers, even on a
/// sparse keyed grid. New jobs ignore this table after a structural edit.
/// Rebuild at a convenient time after streaming settles.
pub struct RouteGuide {
    owner: Arc<()>,
    epoch: u64,
    rows: Vec<Row>,
    step: f32,
    visits: usize,
}

impl RouteGuide {
    /// Build distance fields for one to eight distinct resident landmark
    /// tiles. Choose tiles near opposite ends of common trips. A polygon
    /// reference in a tile is also accepted. Use a finite, positive estimate
    /// of distance per tile crossing, for example the smaller tile dimension.
    /// A larger estimate can favor fewer crossings over shorter travel.
    ///
    /// Construction scans allocated slots and visits the reachable tiles
    /// and outgoing links once per landmark, with binary search per cross-tile
    /// link. Temporary storage is one `usize` per resident tile.
    pub fn new(nav: &NavMesh, landmarks: &[TileRef], step_distance: f32) -> Result<Self, Error> {
        if !(1..=LANDMARKS).contains(&landmarks.len())
            || !(step_distance > 0. && step_distance.is_finite())
        {
            return Err(Error::InvalidParameter("landmarks or tile step distance"));
        }
        let resident = || nav.allocated_slots().filter(|&i| nav.tile(i).is_some());
        let mut rows = reserved(resident().count())?;
        for slot in resident() {
            rows.push(Row {
                slot: slot as u32,
                hops: [UNKNOWN; LANDMARKS],
            });
        }
        let mut guide = Self {
            owner: nav.report_identity().clone(),
            epoch: nav.epoch(),
            rows,
            step: step_distance,
            visits: 0,
        };
        let mut queue = reserved(guide.rows.len())?;
        for (field, &start) in landmarks.iter().enumerate() {
            nav.tile_and_poly_by_ref(start)?;
            let slot = nav.decode_poly_id_tile(start);
            if landmarks[..field]
                .iter()
                .any(|&r| nav.decode_poly_id_tile(r) == slot)
            {
                return Err(Error::InvalidParameter("repeated landmark tile"));
            }
            let seed = guide.index(slot).ok_or(Error::InvalidRef)?;
            queue.clear();
            queue.push(seed);
            guide.rows[seed].hops[field] = 0;
            let mut cursor = 0;
            while cursor < queue.len() {
                let at = queue[cursor];
                cursor += 1;
                let here = guide.rows[at].slot;
                let next_hops = guide.rows[at].hops[field] + 1;
                let tile = nav.tile(here as usize).ok_or(Error::InvalidRef)?;
                for poly in &tile.polys {
                    let mut link = poly.first_link;
                    while link != NULL_LINK {
                        let edge = tile.links[link as usize];
                        link = edge.next;
                        let next = nav.decode_poly_id_tile(edge.r#ref);
                        if edge.r#ref == 0 || next == here {
                            continue;
                        }
                        let i = guide.index(next).ok_or(Error::InvalidRef)?;
                        if guide.rows[i].hops[field] == UNKNOWN {
                            guide.rows[i].hops[field] = next_hops;
                            queue.push(i);
                        }
                    }
                }
            }
            guide.visits = guide.visits.saturating_add(queue.len());
        }
        Ok(guide)
    }

    /// Number of tiles visited during construction, counting each field.
    pub fn tile_visits(&self) -> usize {
        self.visits
    }

    /// Reserved distance table storage in bytes, excluding the handle.
    pub fn table_bytes(&self) -> usize {
        self.rows.capacity() * size_of::<Row>()
    }

    /// Does this table still describe this navmesh's structural revision?
    pub fn is_current(&self, nav: &NavMesh) -> bool {
        Arc::ptr_eq(&self.owner, nav.report_identity()) && self.epoch == nav.epoch()
    }

    fn index(&self, slot: u32) -> Option<usize> {
        // Dense Detour meshes often have no gaps in their slot range.
        let i = slot as usize;
        if self.rows.get(i).is_some_and(|row| row.slot == slot) {
            return Some(i);
        }
        self.rows.binary_search_by_key(&slot, |row| row.slot).ok()
    }
}

pub(in crate::detour) struct Guidance {
    table: Arc<RouteGuide>,
    goal: usize,
    scale: f32,
    pub(super) start: [f32; 3],
}

impl Guidance {
    pub(super) fn new(
        table: &Arc<RouteGuide>,
        nav: &NavMesh,
        filter: &dyn QueryFilter,
        start: [f32; 3],
        end: PolyRef,
    ) -> Option<Self> {
        let scale = filter.uniform_cost()?;
        if !table.is_current(nav) || !(scale > 0. && scale.is_finite()) {
            return None;
        }
        let goal = table.index(nav.decode_poly_id_tile(end))?;
        Some(Self {
            table: table.clone(),
            goal,
            scale,
            start,
        })
    }

    pub(in crate::detour) fn estimate(
        &self,
        nav: &NavMesh,
        current: PolyRef,
        straight: f32,
    ) -> f32 {
        let mut hops = 0;
        if let Some(i) = self.table.index(nav.decode_poly_id_tile(current)) {
            let from = &self.table.rows[i].hops;
            let to = &self.table.rows[self.goal].hops;
            for (&a, &b) in from.iter().zip(to) {
                if b != UNKNOWN {
                    // Unknown starts contribute zero, even for one-way links.
                    hops = hops.max(b.saturating_sub(a));
                }
            }
        }
        let priority = straight.max(self.table.step * hops as f32) * self.scale;
        if priority.is_finite() {
            priority
        } else {
            straight
        }
    }
}
