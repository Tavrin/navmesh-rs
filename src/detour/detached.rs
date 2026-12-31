//! An owned query workspace for applications that borrow the navmesh per step.
use alloc::sync::Arc;
use core::ops::{Deref, DerefMut};

use super::query::{QueryStorage, pool_changed};
use super::scheduler::Touched;
use super::{NavMesh, NavMeshQuery, POLYTYPE_GROUND, Status};
use crate::Error;

// A token owns its pools and can move independently of the workspace.
// Ordinary queries use the existing streaming checks. A checked search
// also binds effective state, border/link configuration and filter rules.
#[derive(Clone)]
pub(super) struct Binding {
    owner: Arc<()>,
    pub(super) epoch: u64,
    checked: Option<Revision>,
}

#[derive(Clone, Copy, PartialEq, Eq)]
struct Revision {
    change: u64,
    config: u64,
    filter: u64,
}

impl Revision {
    fn new(nav: &NavMesh, filter: u64) -> Self {
        Self {
            change: nav.change_epoch(),
            config: nav.query_config,
            filter,
        }
    }

    fn exhausted(self) -> bool {
        self.change == u64::MAX || self.config == u64::MAX || self.filter == u64::MAX
    }
}

impl Binding {
    pub(super) fn new(q: &NavMeshQuery) -> Self {
        Self {
            owner: q.nav().report_identity().clone(),
            epoch: q.nav().epoch(),
            checked: q.filter_revision.map(|r| Revision::new(q.nav(), r)),
        }
    }

    pub(super) fn check(&self, nav: &NavMesh, filter: Option<u64>) -> Result<(), Error> {
        if !Arc::ptr_eq(&self.owner, nav.report_identity()) {
            return Err(Error::MeshChanged);
        }
        match (self.checked, filter) {
            (None, None) => Ok(()),
            (Some(stamp), Some(r))
                if self.epoch == nav.epoch() && stamp == Revision::new(nav, r) =>
            {
                Ok(())
            }
            _ => Err(Error::MeshChanged),
        }
    }

    // Only the workspace can opt in. Independent tokens always use check().
    // A changed structural epoch can mask a simultaneous semantic change,
    // so the latter must be checked independently of change_epoch.
    fn check_streaming(
        &self,
        nav: &NavMesh,
        revision: Revision,
        storage: &QueryStorage,
        touched: Option<&Touched>,
    ) -> Result<(), Error> {
        let q = &storage.query;
        // A landing can be resnapped or disconnected in a resident tile.
        // Removal history alone cannot prove the old off-mesh edge survives.
        let ground = |r| {
            nav.tile_and_poly_by_ref(r)
                .is_ok_and(|(_, p)| p.poly_type() == POLYTYPE_GROUND)
        };
        if !Arc::ptr_eq(&self.owner, nav.report_identity())
            || self
                .checked
                .is_none_or(|old| old.filter != revision.filter || old.config != revision.config)
            || self.epoch >= nav.epoch()
            || q.epoch != self.epoch
            || q.status & (Status::IN_PROGRESS | Status::SUCCESS) == 0
            || q.options != 0
            || nav.global_off_mesh_links()
            || !ground(q.start_ref)
            || !ground(q.end_ref)
        {
            return Err(Error::MeshChanged);
        }

        // The goal may not have been discovered, and a one-poly path
        // allocates no nodes. Also catch identical reloads with the same salt.
        let first = nav.decode_poly_id_tile(q.start_ref);
        let last = nav.decode_poly_id_tile(q.end_ref);
        let stale = if let Some(touched) = touched {
            // Scheduler jobs record every newly allocated node on the same
            // turn. No pool scan or temporary sorted vector on a tile edit.
            touched.off_mesh
                || nav.runtime_links_changed_at() > self.epoch
                || nav.changed_since(self.epoch, &mut |slot| {
                    slot == first || slot == last || touched.contains(slot)
                })
        } else {
            nav.changed_since(self.epoch, &mut |slot| slot == first || slot == last)
                || pool_changed(nav, self.epoch, &storage.node_pool)
                || storage.node_pool.used().iter().any(|node| !ground(node.id))
        };
        if stale {
            return Err(Error::MeshChanged);
        }
        Ok(())
    }

    pub(super) fn is_checked(&self) -> bool {
        self.checked.is_some()
    }
}

/// A reusable [`NavMeshQuery`] workspace that holds no mesh borrow between steps.
///
/// Call [`attach`](Self::attach) or [`attach_streaming`](Self::attach_streaming)
/// each frame. Dropping the [`AttachedQuery`]
/// returns the pools, queue and sliced A* state to the workspace. The first
/// attachment binds the workspace until [`reset`](Self::reset), including
/// after finalization. Use an independent workspace for each sliced A* job.
/// Until finalization or reset, starting another sliced path, a synchronous
/// path, a random point around a circle, or a synchronous Dijkstra search
/// returns [`Error::InvalidParameter`] without replacing the active path.
/// Searches with independent pools, such as a resumable circle, can interleave.
/// Updating or finalizing a sliced path before initialization, after reset or
/// after finalization returns [`Error::InvalidParameter`] on this workspace.
///
/// Resumable tokens such as [`super::PolysAroundSearch`] own separate pools.
/// Keep the token alongside the workspace. A token started through an
/// attachment requires a checked attachment with the same mesh and revisions
/// to resume, even after resetting or replacing the workspace.
///
/// ```
/// use navmesh_rs::detour::{DetachedQuery, NavMesh, PolyRef, QueryFilter, Status};
/// use navmesh_rs::Error;
///
/// // After init_sliced_find_path on an earlier attachment, spend at most
/// // eight expansions. Finalization is separate and has no expansion budget.
/// fn step(storage: &mut DetachedQuery, nav: &NavMesh, filter: &dyn QueryFilter,
///         revision: u64, path: &mut Vec<PolyRef>) -> Result<Status, Error> {
///     let mut q = storage.attach(nav, revision)?;
///     let (status, _) = q.update_sliced_find_path(8, filter)?;
///     if status.is_in_progress() {
///         return Ok(status);
///     }
///     q.finalize_sliced_find_path(filter, path, 128)
/// }
/// ```
pub struct DetachedQuery {
    storage: Option<QueryStorage>,
    // The attachment policy stays fixed until reset, even after finalization.
    binding: Option<(Binding, bool)>,
}

impl DetachedQuery {
    pub(super) fn reserved_bytes(&self) -> usize {
        self.storage
            .as_ref()
            .map_or(0, QueryStorage::reserved_bytes)
    }

    /// Allocates idle pools with the same capacity limits as [`NavMeshQuery::new`].
    /// The initial mesh is borrowed only during construction.
    pub fn new(nav: &NavMesh, max_nodes: usize) -> Result<Self, Error> {
        Ok(Self {
            storage: Some(QueryStorage::new(nav, max_nodes)?),
            binding: None,
        })
    }

    /// Borrows the mesh for one step. Moving the mesh is fine. A clone, a
    /// change to [`NavMesh::epoch`] or [`NavMesh::change_epoch`], or a new
    /// filter revision returns [`Error::MeshChanged`] without consuming the
    /// storage. Reset and restart with fresh endpoints in that case. The
    /// maximum value of any revision is reserved for exhaustion.
    ///
    /// The caller supplies a revision identifying the filter's pass and cost
    /// rules, including external state. Use zero for a single fixed filter.
    /// When moving tokens between workspaces, give different rules different
    /// revisions across those workspaces. Change the revision whenever the
    /// rules change, never recycle or wrap it, and use the same filter
    /// semantics for all operations within a step. The library cannot detect
    /// changed filter values at the same revision. Keep query fixes stable
    /// during the search. Changes to [`NavMesh::mark_known`] declarations
    /// and global off-mesh link resolution invalidate the search too.
    pub fn attach<'s, 'nav>(
        &'s mut self,
        nav: &'nav NavMesh,
        filter_revision: u64,
    ) -> Result<AttachedQuery<'s, 'nav>, Error> {
        self.attach_checked(nav, filter_revision, false, None)
    }

    /// Like [`attach`](Self::attach), but an active ground-only sliced A* job
    /// with `options == 0` may continue after tile additions or removal of
    /// untouched tiles. Use this method from initialization through finalization. Changing
    /// attachment policy requires [`reset`](Self::reset).
    ///
    /// Newly accessible routes may be missed. Restart if the result must
    /// reflect all additions. Unloading, replacing or removing a tile holding
    /// either endpoint or any search node invalidates the job, even after an
    /// identical reload. Missing removal history, runtime link changes,
    /// polygon state or modifier edits, border configuration changes, another
    /// mesh, and a changed filter revision return [`Error::MeshChanged`].
    /// The filter revision contract and exhaustion rules of [`attach`](Self::attach)
    /// still apply. A failed attachment leaves the workspace intact.
    ///
    /// This exception also covers a completed path awaiting either form of
    /// finalization. Idle and finalized workspaces, any-angle paths and
    /// independent resumable tokens retain strict revision checks. Raycasts
    /// can visit tiles outside the sliced node pool. Global off-mesh resolution
    /// must be disabled and both endpoints and all queued or visited nodes
    /// must be ground polygons. Streaming can move an off-mesh landing without
    /// removing its owning tile.
    pub fn attach_streaming<'s, 'nav>(
        &'s mut self,
        nav: &'nav NavMesh,
        filter_revision: u64,
    ) -> Result<AttachedQuery<'s, 'nav>, Error> {
        self.attach_checked(nav, filter_revision, true, None)
    }

    pub(super) fn validate(
        &self,
        nav: &NavMesh,
        filter_revision: u64,
        streaming: bool,
        touched: Option<&Touched>,
    ) -> Result<(), Error> {
        let revision = Revision::new(nav, filter_revision);
        if nav.epoch() == u64::MAX || revision.exhausted() {
            return Err(Error::MeshChanged);
        }
        if let Some((binding, bound_streaming)) = &self.binding {
            if *bound_streaming != streaming {
                return Err(Error::MeshChanged);
            }
            if streaming && binding.epoch != nav.epoch() {
                let storage = self.storage.as_ref().ok_or(Error::Failed)?;
                binding.check_streaming(nav, revision, storage, touched)?;
            } else {
                binding.check(nav, Some(filter_revision))?;
            }
        }
        Ok(())
    }

    pub(super) fn attach_checked<'s, 'nav>(
        &'s mut self,
        nav: &'nav NavMesh,
        filter_revision: u64,
        streaming: bool,
        touched: Option<&Touched>,
    ) -> Result<AttachedQuery<'s, 'nav>, Error> {
        self.validate(nav, filter_revision, streaming, touched)?;
        let mut query = self.storage.take().ok_or(Error::Failed)?.attach(nav);
        query.filter_revision = Some(filter_revision);
        query.streaming = streaming;
        if streaming && query.query.status & (Status::IN_PROGRESS | Status::SUCCESS) != 0 {
            // The interval has been checked. Future resumes need only the
            // removal history since this step, even for long-lived searches.
            query.query.epoch = nav.epoch();
        }
        Ok(AttachedQuery {
            slot: self,
            query: Some(query),
        })
    }

    /// Cancels any sliced path and clears all search results and bindings
    /// while keeping pool capacity and configured fixes. The next attachment
    /// can use another mesh or filter. Drop any external tokens separately.
    pub fn reset(&mut self) {
        if let Some(storage) = &mut self.storage {
            storage.clear();
        }
        self.binding = None;
    }
}

/// A checked step over a live navmesh. Dereferences to [`NavMeshQuery`].
/// Let it go out of scope or call [`detach`](Self::detach) to end the borrow.
/// Leaking this guard also leaks its storage and prevents further attachments.
pub struct AttachedQuery<'s, 'nav> {
    slot: &'s mut DetachedQuery,
    // Always Some until Drop, which moves the owned pools back into slot.
    query: Option<NavMeshQuery<'nav>>,
}

impl AttachedQuery<'_, '_> {
    /// Returns the workspace to its owner, retaining the current search.
    pub fn detach(self) {
        drop(self);
    }
}

impl<'nav> Deref for AttachedQuery<'_, 'nav> {
    type Target = NavMeshQuery<'nav>;

    fn deref(&self) -> &Self::Target {
        self.query.as_ref().expect("query present until drop")
    }
}

impl DerefMut for AttachedQuery<'_, '_> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        self.query.as_mut().expect("query present until drop")
    }
}

impl Drop for AttachedQuery<'_, '_> {
    fn drop(&mut self) {
        if let Some(query) = self.query.take() {
            // Derive the stamp from the actual query, even if the caller
            // swapped two attached queries through DerefMut.
            self.slot.binding = query
                .filter_revision
                .map(|_| (Binding::new(&query), query.streaming));
            self.slot.storage = Some(query.detach());
            if self.slot.binding.is_none() {
                // A plain query was swapped in. Its history is unchecked.
                self.slot.reset();
            }
        }
    }
}
