//! Recyclable storage for one Recast worker.

use alloc::vec::Vec;
use core::mem::{self, size_of};

use super::{CompactCell, CompactSpan, Span};
use crate::{Error, Workspace};

/// Cumulative observations of the buffers handled by a [`BuildScratch`].
///
/// Counts successful allocation and reallocation requests through this
/// scratch object, including the full new size on growth. Span pool growth
/// is recorded only when the heightfield is recycled, by the receiving
/// scratch object. A cloned field reports only growth after cloning.
/// Excludes the allocations made by cloning, results, other stage
/// allocations, allocator overhead and stack space.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[non_exhaustive]
pub struct ScratchStats {
    /// Allocation and growth requests on the tracked buffers.
    pub allocations: usize,
    /// Sum of the new capacities requested in bytes.
    pub requested_bytes: usize,
    /// Largest number of bytes retained at once.
    pub peak_retained_bytes: usize,
}

/// Bounded buffer storage for repeated builds on one worker.
///
/// Use the `*_with_scratch` variants of [`super::Heightfield::new`],
/// [`super::CompactHeightfield::build`] and [`super::PolyMeshDetail::build`].
/// Return each field with its `recycle` method after its last use. The next
/// build takes empty vectors and reinitializes all cells and spans. No input
/// geometry, validation results or triangulations are reused across builds.
///
/// The cap covers *idle vector capacity*. Active stages still charge their
/// full cold sizes to [`Workspace`], including when reusing a vector.
/// [`Self::release`] frees all retained storage. A zero cap disables retention.
#[derive(Debug)]
pub struct BuildScratch {
    pub(super) storage: Storage,
    pub(super) heads: Vec<u32>,
    pub(super) pool: Vec<Span>,
    pub(super) cells: Vec<CompactCell>,
    pub(super) spans: Vec<CompactSpan>,
    pub(super) areas: Vec<u8>,
    pub(super) bounds: Vec<i32>,
    pub(super) poly: Vec<f32>,
    pub(super) patch: Vec<u16>,
    #[cfg(feature = "detour")]
    indices: Vec<i32>,
    #[cfg(feature = "detour")]
    triangle_areas: Vec<u8>,
    pub(super) cache_detail: bool,
}

impl BuildScratch {
    /// Constructs empty storage with a byte ceiling and detail caching enabled.
    /// No memory is allocated until the first build.
    pub fn new(max_retained_bytes: usize) -> Self {
        Self {
            storage: Storage {
                limit: max_retained_bytes,
                bytes: 0,
                stats: ScratchStats::default(),
            },
            heads: Vec::new(),
            pool: Vec::new(),
            cells: Vec::new(),
            spans: Vec::new(),
            areas: Vec::new(),
            bounds: Vec::new(),
            poly: Vec::new(),
            patch: Vec::new(),
            #[cfg(feature = "detour")]
            indices: Vec::new(),
            #[cfg(feature = "detour")]
            triangle_areas: Vec::new(),
            cache_detail: true,
        }
    }

    /// Enables or disables the per-polygon detail refinement cache. This is
    /// independent of the retained byte limit.
    pub fn set_detail_cache(&mut self, enabled: bool) {
        self.cache_detail = enabled;
    }

    /// Maximum idle vector capacity in bytes.
    pub fn max_retained_bytes(&self) -> usize {
        self.storage.limit
    }

    /// Current idle vector capacity in bytes.
    pub fn retained_bytes(&self) -> usize {
        self.storage.bytes
    }

    /// Cumulative capacity requests, including the high-water mark.
    pub fn stats(&self) -> ScratchStats {
        self.storage.stats
    }

    /// Drop all retained vectors, keeping the cap, settings and statistics.
    pub fn release(&mut self) {
        let mut empty = Self::new(self.storage.limit);
        empty.cache_detail = self.cache_detail;
        empty.storage.stats = self.storage.stats;
        *self = empty;
    }

    #[cfg(feature = "detour")]
    pub(crate) fn triangles(
        &mut self,
        ws: &mut Workspace,
        count: usize,
    ) -> Result<(Vec<i32>, Vec<u8>), Error> {
        let n = count.checked_mul(3).ok_or(Error::SizeOverflow)?;
        Ok((
            self.storage.take(ws, &mut self.indices, n)?,
            self.storage.take(ws, &mut self.triangle_areas, count)?,
        ))
    }

    #[cfg(feature = "detour")]
    pub(crate) fn recycle_triangles(&mut self, indices: Vec<i32>, areas: Vec<u8>) {
        self.storage.keep(&mut self.indices, indices);
        self.storage.keep(&mut self.triangle_areas, areas);
    }
}

#[derive(Debug)]
pub(super) struct Storage {
    limit: usize,
    bytes: usize,
    pub(super) stats: ScratchStats,
}

impl Storage {
    pub(super) fn remove<T>(&mut self, slot: &mut Vec<T>) -> Vec<T> {
        self.bytes -= slot.capacity() * size_of::<T>();
        mem::take(slot)
    }

    fn take<T>(
        &mut self,
        ws: &mut Workspace,
        slot: &mut Vec<T>,
        n: usize,
    ) -> Result<Vec<T>, Error> {
        ws.charge_bytes::<T>(n)?;
        let mut v = self.remove(slot);
        if n > v.capacity() {
            v.try_reserve_exact(n)
                .map_err(|_| Error::AllocationFailed)?;
            self.stats.record::<T>(n);
        }
        Ok(v)
    }

    pub(super) fn filled<T: Copy>(
        &mut self,
        ws: &mut Workspace,
        slot: &mut Vec<T>,
        n: usize,
        value: T,
    ) -> Result<Vec<T>, Error> {
        let mut v = self.take(ws, slot, n)?;
        v.resize(n, value);
        Ok(v)
    }

    pub(super) fn keep<T>(&mut self, slot: &mut Vec<T>, mut v: Vec<T>) {
        let bytes = v.capacity() * size_of::<T>();
        let remaining = self.bytes - slot.capacity() * size_of::<T>();
        // An oversized field must not evict other buffers or exceed the cap.
        if bytes <= self.limit - remaining && v.capacity() > slot.capacity() {
            v.clear();
            *slot = v;
            self.bytes = remaining + bytes;
            self.stats.peak_retained_bytes = self.stats.peak_retained_bytes.max(self.bytes);
        }
    }
}

impl ScratchStats {
    pub(super) fn record<T>(&mut self, n: usize) {
        self.allocations = self.allocations.saturating_add(1);
        self.requested_bytes = self.requested_bytes.saturating_add(n * size_of::<T>());
    }
}
