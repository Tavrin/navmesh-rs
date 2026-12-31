//! Ground corridor repair. Hint references are untrusted until their own turn.

use alloc::vec::Vec;

use super::{Error, PathFrame, Phase, PolyRef, QueryFilter, Status, Touched};
use crate::detour::{NavMeshQuery, POLYTYPE_GROUND};

#[derive(Default)]
pub(super) struct Repair {
    // Paid for at admission only in slots that have received hints.
    path: Vec<PolyRef>,
    owned: bool,
    // Sort indices, not references. A bridge must not double back onto a
    // retained prefix or suffix, even if a damaged interval is very long.
    order: Vec<u16>,
    start: [f32; 3],
    end: [f32; 3],
    previous_ok: bool,
    left: Option<usize>,
    right: usize,
    pub(super) active: bool,
}

impl Repair {
    pub(super) fn reserved_bytes(&self) -> usize {
        self.path.capacity() * size_of::<PolyRef>() + self.order.capacity() * size_of::<u16>()
    }

    pub(super) fn prepare(
        &mut self,
        hint: &[PolyRef],
        start: [f32; 3],
        end: [f32; 3],
    ) -> Result<(), Error> {
        self.path.clear();
        self.path
            .try_reserve_exact(hint.len())
            .map_err(|_| Error::AllocationFailed)?;
        self.reserve_order(hint.len())?;
        self.path.extend_from_slice(hint);
        self.order
            .extend(0..u16::try_from(hint.len()).map_err(|_| Error::LimitExceeded)?);
        self.order.sort_unstable_by_key(|&i| hint[usize::from(i)]);
        if self
            .order
            .windows(2)
            .any(|p| hint[usize::from(p[0])] == hint[usize::from(p[1])])
        {
            return Err(Error::InvalidParameter(
                "corridor contains a repeated polygon",
            ));
        }
        self.reset(start, end);
        Ok(())
    }

    fn reset(&mut self, start: [f32; 3], end: [f32; 3]) {
        self.start = start;
        self.end = end;
        self.previous_ok = true;
        self.left = None;
        self.right = 0;
    }

    pub(super) fn reserve_order(&mut self, len: usize) -> Result<(), Error> {
        self.order.clear();
        self.order
            .try_reserve_exact(len)
            .map_err(|_| Error::AllocationFailed)
    }

    pub(super) fn take_path(&mut self, hint: Vec<PolyRef>, start: [f32; 3], end: [f32; 3]) {
        self.path = hint;
        self.owned = true;
        self.reset(start, end);
        self.active = true;
    }

    pub(super) fn release(&mut self) {
        if self.owned {
            self.path = Vec::new();
            self.owned = false;
        }
    }

    // Heapsort a permutation in place. Each turn adds or drains up to
    // eight indices with at most 16 heap levels per index (u16 capacity).
    // Only the incremental API uses this, preserving synchronous errors
    // for the original borrowed-slice submissions.
    pub(super) fn prepare_step(
        &mut self,
        at: usize,
        output: &mut [PolyRef],
    ) -> Result<Phase, Error> {
        let path = &self.path;
        let order = &mut self.order;
        let len = path.len();
        let end = (at + 8).min(2 * len);
        let key = |i: u16| path[usize::from(i)];
        for i in at..end {
            if i < len {
                output[i] = path[i];
                order.push(i as u16);
                let mut child = i;
                while child > 0 {
                    let parent = (child - 1) / 2;
                    if key(order[parent]) >= key(order[child]) {
                        break;
                    }
                    order.swap(parent, child);
                    child = parent;
                }
            } else {
                let last = 2 * len - 1 - i;
                order.swap(0, last);
                if last + 1 < len && key(order[last]) == key(order[last + 1]) {
                    return Err(Error::InvalidParameter(
                        "corridor contains a repeated polygon",
                    ));
                }
                let mut parent = 0;
                while 2 * parent + 1 < last {
                    let mut child = 2 * parent + 1;
                    if child + 1 < last && key(order[child + 1]) > key(order[child]) {
                        child += 1;
                    }
                    if key(order[parent]) >= key(order[child]) {
                        break;
                    }
                    order.swap(parent, child);
                    parent = child;
                }
            }
        }
        Ok(if end == 2 * len {
            Phase::Check(0)
        } else {
            Phase::Prepare(end)
        })
    }

    /// Check polygon i and the forward portal into it. Both endpoints of
    /// each broken edge delimit a single interval to search across.
    pub(super) fn check(
        &mut self,
        i: usize,
        q: &NavMeshQuery,
        filter: &dyn QueryFilter,
        touched: &mut Touched,
        stats: &mut PathFrame,
    ) -> Result<Phase, Error> {
        let r = self.path[i];
        let last = i + 1 == self.path.len();
        let pass = if let Ok(tp) = q.valid_tp(r) {
            touched.insert(q.nav().decode_poly_id_tile(r));
            if tp.2.poly_type() == POLYTYPE_GROUND {
                q.passes_filter(tp, filter)
            } else {
                // Keep checking both ground endpoints before falling back.
                touched.off_mesh = true;
                true
            }
        } else {
            false
        };
        if (i == 0 || last) && !pass {
            return Err(Error::InvalidRef);
        }
        stats.hint_checks += 1;
        if i > 0 && (!pass || !self.previous_ok || q.portal_points(self.path[i - 1], r).is_err()) {
            self.left.get_or_insert(i - 1);
            self.right = i;
        }
        self.previous_ok = pass;
        if !last {
            Ok(Phase::Check(i + 1))
        } else if touched.off_mesh || (self.left == Some(0) && self.right == i) {
            // Initial search is still untouched. Use it as submitted.
            self.active = false;
            stats.fallbacks += 1;
            Ok(Phase::Search)
        } else if self.left.is_some() {
            Ok(Phase::Bridge)
        } else {
            stats.revalidated += 1;
            Ok(Phase::Ready(Ok(Status::OK)))
        }
    }

    pub(super) fn begin(
        &mut self,
        q: &mut NavMeshQuery,
        filter: &dyn QueryFilter,
        from: &mut usize,
        capacity: usize,
        retry: bool,
    ) -> Result<Phase, Error> {
        // Retire at most 32 old node lookups in a turn, including on a
        // failed large bridge. The initial start node fits in a single turn.
        if !q.node_pool.discard_batch() {
            return Ok(if retry { Phase::Retry } else { Phase::Bridge });
        }
        let (a, b) = if retry {
            self.active = false;
            (0, self.path.len() - 1)
        } else {
            (self.left.ok_or(Error::Failed)?, self.right)
        };
        let start = self.path[a];
        let end = self.path[b];
        let p = if a == 0 {
            self.start
        } else {
            q.closest_point_on_poly_boundary(start, &self.start)?
        };
        let t = if b + 1 == self.path.len() {
            self.end
        } else {
            q.closest_point_on_poly_boundary(end, &self.end)?
        };
        // The suffix is already in place from admission. A retry overwrites
        // the entire output starting at the end of the buffer.
        *from = capacity - (self.path.len() - b - 1);
        q.query = Default::default();
        q.init_sliced_find_path(start, end, &p, &t, filter, 0)?;
        Ok(Phase::Search)
    }

    pub(super) fn fits(&self, id: PolyRef, from: usize) -> bool {
        let Some(left) = self.left else { return false };
        if from <= left {
            return false;
        }
        if let Ok(p) = self
            .order
            .binary_search_by_key(&id, |&i| self.path[usize::from(i)])
        {
            let at = usize::from(self.order[p]);
            if at < left || at > self.right {
                return false;
            }
        }
        true
    }

    pub(super) fn before(&self, status: Status, stats: &mut PathFrame) -> Phase {
        if self.active {
            if let Some(n) = self.left.filter(|&n| n != 0) {
                return Phase::Prefix(n);
            }
            stats.repaired += 1;
        }
        Phase::Ready(Ok(status))
    }

    pub(super) fn prefix(&self, i: usize) -> PolyRef {
        self.path[i]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bounded_hint_index_matches_full_sort_at_boundaries() -> Result<(), Error> {
        for len in [2, 4, 5, 7, 8, 9, 257, u16::MAX as usize] {
            let path: Vec<PolyRef> = (0..len)
                .map(|x| (x as PolyRef).wrapping_mul(0x9e37_79b9))
                .collect();
            let mut eager = Repair::default();
            eager.prepare(&path, [0.; 3], [0.; 3])?;
            let mut owned = Repair::default();
            owned.reserve_order(len)?;
            owned.take_path(path.clone(), [0.; 3], [0.; 3]);
            let mut out = alloc::vec![0;len];
            let mut next = Phase::Prepare(0);
            let mut steps = 0;
            while let Phase::Prepare(at) = next {
                next = owned.prepare_step(at, &mut out)?;
                steps += 1;
            }
            assert!(matches!(next, Phase::Check(0)));
            assert_eq!(steps, (len * 2).div_ceil(8));
            assert_eq!(out, path);
            assert_eq!(owned.order, eager.order);
        }
        Ok(())
    }
}
