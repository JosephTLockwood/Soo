//! robot.BeadGrid queries: the deposited beads as rounded slabs in a uniform grid. The grid itself
//! is built by the Python reference (once per query reach) and handed over as arrays; only the
//! per-point queries run here, in the reference's order of operations.

use crate::geom::{add, dot, norm, scale, sub, V3};
use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};

/// Cell keys are already well spread integers: one multiply is hash enough.
#[derive(Default)]
pub struct KeyHasher(u64);

impl Hasher for KeyHasher {
    fn finish(&self) -> u64 {
        self.0
    }
    fn write(&mut self, _bytes: &[u8]) {
        unreachable!("only i64 keys are hashed");
    }
    fn write_i64(&mut self, k: i64) {
        let x = (k as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15);
        self.0 = x ^ (x >> 29);
    }
}

pub struct Grid {
    pub a: Vec<V3>,
    pub u: Vec<V3>,
    pub v: Vec<V3>,
    pub len: Vec<f64>,
    pub order: Vec<i64>,
    pub r: f64,
    pub half_flat: f64,
    pub cell: f64,
    /// cell key -> range in `seg` (the reference's sorted `keys` / `seg` arrays)
    cells: HashMap<i64, (u32, u32), BuildHasherDefault<KeyHasher>>,
    seg: Vec<u32>,
}

impl Grid {
    /// From arrays lib.rs::grid_from has checked (equal lengths, seg inside, keys sorted, finite).
    #[allow(clippy::too_many_arguments)]
    pub fn new(a: Vec<V3>, u: Vec<V3>, v: Vec<V3>, len: Vec<f64>, order: Vec<i64>, r: f64, half_flat: f64, cell: f64,
               keys: &[i64], seg: &[i64]) -> Grid {
        let mut cells: HashMap<i64, (u32, u32), BuildHasherDefault<KeyHasher>> = HashMap::default();
        let mut i = 0;
        while i < keys.len() {
            let mut j = i + 1;
            while j < keys.len() && keys[j] == keys[i] {
                j += 1;
            }
            cells.insert(keys[i], (i as u32, j as u32));
            i = j;
        }
        Grid { a, u, v, len, order, r, half_flat, cell, cells, seg: seg.iter().map(|&s| s as u32).collect() }
    }

    #[inline]
    fn key(&self, p: V3) -> i64 {
        const OFF: i64 = 1 << 19;
        const K: i64 = 1 << 20;
        let c0 = (p[0] / self.cell).floor() as i64 + OFF;
        let c1 = (p[1] / self.cell).floor() as i64 + OFF;
        let c2 = (p[2] / self.cell).floor() as i64 + OFF;
        (c0.wrapping_mul(K).wrapping_add(c1)).wrapping_mul(K).wrapping_add(c2)
    }

    /// BeadGrid.distance: from p to slab `s` (negative inside).
    #[inline]
    fn distance(&self, p: V3, s: usize) -> f64 {
        let d = sub(p, self.a[s]);
        let t = dot(d, self.u[s]).max(0.0).min(self.len[s]);
        let lat = dot(d, self.v[s]).max(-self.half_flat).min(self.half_flat);
        let closest = add(add(self.a[s], scale(self.u[s], t)), scale(self.v[s], lat));
        norm(sub(p, closest)) - self.r
    }

    /// BeadGrid.nearest_hits for one point: the nearest slab deposited before program position
    /// `order` that is closer than `limit` (the first of equally near ones, as the reference's
    /// stable sort keeps it).
    pub fn nearest(&self, p: V3, order: i64, limit: f64) -> Option<(usize, f64)> {
        let &(i, j) = self.cells.get(&self.key(p))?;
        let mut best: Option<(usize, f64)> = None;
        for &s in &self.seg[i as usize..j as usize] {
            let s = s as usize;
            if self.order[s] < order {
                let d = self.distance(p, s);
                if d < limit && best.map_or(true, |(_, bd)| d < bd) {
                    best = Some((s, d));
                }
            }
        }
        best
    }

    /// Whether nearest() would find anything (the coarse first look needs no more).
    pub fn any(&self, p: V3, order: i64, limit: f64) -> bool {
        let Some(&(i, j)) = self.cells.get(&self.key(p)) else { return false };
        self.seg[i as usize..j as usize].iter().any(|&s| self.order[s as usize] < order && self.distance(p, s as usize) < limit)
    }
}

/// robot.band_points for one segment: calls f(point) for points at <= step spacing along a->b,
/// only where z < thr.
#[inline]
pub fn band_points(a: V3, b: V3, thr: f64, step: f64, mut f: impl FnMut(V3)) {
    let (z0, z1) = (a[2], b[2]);
    if z0 >= thr && z1 >= thr {
        return;
    }
    let dz = z1 - z0;
    let tc = if dz.abs() > 1e-12 { ((thr - z0) / dz).max(0.0).min(1.0) } else { 0.0 };
    let t0 = if z0 < thr { 0.0 } else { tc };
    let t1 = if z1 < thr { 1.0 } else { tc };
    let d = sub(b, a);
    let span = (t1 - t0) * norm(d);
    let n = (span / step).ceil() as i64 + 1;
    let den = (n - 1).max(1) as f64;
    for k in 0..n {
        let t = t0 + (t1 - t0) * (k as f64) / den;
        f(add(a, scale(d, t)));
    }
}
