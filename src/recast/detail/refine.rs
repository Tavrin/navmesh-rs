//! Optional scratch for one polygon. Vertices are only appended until
//! refinement finishes, so an ordered index tuple fixes the float operands.

use super::{EV_UNDEF, dist_pt_tri, dist_to_tri_mesh};

const MAX_VERTS: usize = 127;
const MAX_TRIS: usize = 255;
const END: u16 = u16::MAX;

// Keep the extra stack frame off the ordinary path and small polygons.
#[inline(never)]
pub(super) fn cached<T>(run: impl FnOnce(Option<&mut Refinement>) -> T) -> T {
    run(Some(&mut Refinement {
        facets: Facets {
            heads: [END; MAX_VERTS],
            next: [END; MAX_VERTS * 10],
            candidates: [Candidate::default(); 256],
        },
        faces: [0; 512],
        generation: 0,
        changed: [0; MAX_TRIS],
        count: 0,
        nearest: [Nearest::default(); 512],
        fallback: false,
    }))
}

pub(super) struct Facets {
    // Intrusive lists by lesser endpoint. A rebuild only resets the heads.
    heads: [u16; MAX_VERTS],
    next: [u16; MAX_VERTS * 10],
    candidates: [Candidate; 256],
}

#[derive(Clone, Copy, Default)]
struct Candidate {
    edge: u16,
    scanned: u8,
    point: u8,
    x: f32,
    z: f32,
    radius: f32,
}

impl Facets {
    pub(super) fn reset_edges(&mut self) {
        self.heads.fill(END);
    }

    pub(super) fn insert(&mut self, s: i32, t: i32, i: usize) {
        let head = &mut self.heads[s.min(t) as usize];
        self.next[i] = *head;
        *head = i as u16;
    }

    pub(super) fn find(&self, edges: &[i32], s: i32, t: i32) -> i32 {
        let mut i = self.heads[s.min(t) as usize];
        while i != END {
            let e = &edges[usize::from(i) * 4..];
            if (e[0] == s && e[1] == t) || (e[0] == t && e[1] == s) {
                return i32::from(i);
            }
            i = self.next[usize::from(i)];
        }
        EV_UNDEF
    }

    // Direction matters: reversing the edge changes which half-plane is
    // searched. Collisions evict an entry and never identify distinct edges.
    fn key(s: i32, t: i32) -> (usize, u16) {
        let pair = ((s << 7) | t) as u16;
        ((pair.wrapping_mul(40503) >> 8) as usize, pair)
    }

    pub(super) fn resume(&self, s: i32, t: i32) -> Option<(i32, i32, [f32; 3], f32)> {
        let (i, edge) = Self::key(s, t);
        let c = self.candidates[i];
        (c.edge == edge && c.scanned != 0).then_some((
            i32::from(c.scanned),
            i32::from(c.point),
            [c.x, 0.0, c.z],
            c.radius,
        ))
    }

    pub(super) fn remember(&mut self, s: i32, t: i32, n: usize, pt: i32, c: [f32; 3], r: f32) {
        let (i, edge) = Self::key(s, t);
        self.candidates[i] = Candidate {
            edge,
            scanned: n as u8,
            point: pt as u8,
            x: c[0],
            z: c[2],
            radius: r,
        };
    }
}

#[derive(Clone, Copy, Default)]
struct Nearest {
    face: u32,
    distance: f32,
}

pub(super) struct Refinement {
    pub(super) facets: Facets,
    // Ordered vertex triplet in the low 24 bits, current iteration in
    // the high 8. At most 127 iterations, including the initial hull.
    faces: [u32; 512],
    generation: u32,
    changed: [u32; MAX_TRIS],
    count: usize,
    nearest: [Nearest; 512],
    fallback: bool,
}

fn key(t: &[i32]) -> u32 {
    (t[0] as u32) | ((t[1] as u32) << 8) | ((t[2] as u32) << 16)
}

fn slot(face: u32) -> usize {
    (face.wrapping_mul(0x9e37_79b9) >> 23) as usize
}

impl Refinement {
    pub(super) fn begin(&mut self, tris: &[i32]) {
        if tris.len() / 4 > MAX_TRIS {
            // The final format cap is applied after refinement. Never drop
            // any intermediate faces just to fit the index.
            self.fallback = true;
            return;
        }
        let previous = self.generation;
        self.generation += 1 << 24;
        self.count = 0;
        for t in tris.chunks_exact(4) {
            let f = key(t);
            let record = &mut self.faces[slot(f)];
            if previous == 0 || *record != (previous | f) {
                self.changed[self.count] = f;
                self.count += 1;
            }
            *record = self.generation | f;
        }
    }

    pub(super) fn distance(&mut self, i: usize, p: &[f32], verts: &[f32], tris: &[i32]) -> f32 {
        if self.fallback || i >= self.nearest.len() {
            return dist_to_tri_mesh(p, verts, tris);
        }
        let best = &mut self.nearest[i];
        let vertex = |index: u32| &verts[(index & 255) as usize * 3..];
        let measure = |best: &mut Nearest, f: u32| {
            let d = dist_pt_tri(p, vertex(f), vertex(f >> 8), vertex(f >> 16));
            if d < best.distance {
                *best = Nearest {
                    face: f,
                    distance: d,
                };
            }
        };
        // A surviving minimizer is still optimal over every surviving
        // face. Test all additions, even when the old winner is interior:
        // the barycentric tolerance allows overlapping candidates. A lost
        // witness or a hash collision always triggers a complete scan.
        if best.face != 0 && self.faces[slot(best.face)] == (self.generation | best.face) {
            for &f in &self.changed[..self.count] {
                measure(best, f);
            }
        } else {
            *best = Nearest {
                face: 0,
                distance: f32::MAX,
            };
            for t in tris.chunks_exact(4) {
                measure(best, key(t));
            }
        }
        if best.distance == f32::MAX {
            -1.0
        } else {
            best.distance
        }
    }
}
