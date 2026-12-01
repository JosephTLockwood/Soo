//! Small vector helpers and the two geometric tests, written in the same order of operations as
//! the numpy reference (arc3d_krl/robot.py), so that given the same inputs they return the same
//! bits: sums of three terms are ((x + y) + z), as numpy's `.sum(axis=1)` adds them.

pub type V3 = [f64; 3];
pub type M3 = [[f64; 3]; 3];

#[inline]
pub fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline]
pub fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
pub fn scale(a: V3, s: f64) -> V3 {
    [a[0] * s, a[1] * s, a[2] * s]
}

#[inline]
pub fn dot(a: V3, b: V3) -> f64 {
    (a[0] * b[0] + a[1] * b[1]) + a[2] * b[2]
}

#[inline]
pub fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}

#[inline]
pub fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

#[inline]
pub fn matvec(m: &M3, v: V3) -> V3 {
    [dot(m[0], v), dot(m[1], v), dot(m[2], v)]
}

pub fn matmul(a: &M3, b: &M3) -> M3 {
    let mut out = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            out[i][j] = (a[i][0] * b[0][j] + a[i][1] * b[1][j]) + a[i][2] * b[2][j];
        }
    }
    out
}

#[inline]
fn clip01(x: f64) -> f64 {
    // numpy.clip(x, 0, 1) = minimum(maximum(x, 0), 1)
    x.max(0.0).min(1.0)
}

/// robot.clip_outside_sphere for one segment: the part of a-b outside the sphere (c, r), the longer
/// piece when the sphere cuts it in two. (a, b, usable).
pub fn clip_outside_sphere(a: V3, b: V3, c: V3, r: f64) -> (V3, V3, bool) {
    let d = sub(b, a);
    let f = sub(a, c);
    let aa = dot(d, d).max(1e-18);
    let bb = dot(f, d);
    let cc = dot(f, f) - r * r;
    let disc = bb * bb - aa * cc;
    let root = disc.max(0.0).sqrt();
    let t0 = (-bb - root) / aa;
    let t1 = (-bb + root) / aa;
    let cuts = disc > 0.0 && t1 > 0.0 && t0 < 1.0;
    let before = clip01(t0);
    let after = 1.0 - clip01(t1);
    let use_after = after > before;
    let lo = if cuts && use_after { clip01(t1) } else { 0.0 };
    let hi = if cuts && !use_after { clip01(t0) } else { 1.0 };
    let usable = !cuts || before.max(after) > 1e-9;
    (add(a, scale(d, lo)), add(a, scale(d, hi)), usable)
}

#[inline]
fn box_dist(a: V3, d: V3, t: f64, lo: V3, hi: V3) -> f64 {
    let mut e = [0.0; 3];
    for i in 0..3 {
        let p = a[i] + t * d[i];
        e[i] = (lo[i] - p).max(0.0).max(p - hi[i]);
    }
    dot(e, e).sqrt()
}

/// robot.segment_box_within for one segment: whether a-b comes within `limit` of the box lo-hi.
/// The same golden-section search with the same bounds, step for step.
pub fn segment_box_within(a: V3, b: V3, lo: V3, hi: V3, limit: f64, iters: usize) -> bool {
    let ab = sub(b, a);
    let seg_len = norm(ab);
    let ends = box_dist(a, ab, 0.0, lo, hi).min(box_dist(a, ab, 1.0, lo, hi));
    if ends < limit {
        return true;
    }
    if !(ends - seg_len < limit) {
        return false; // no point of the segment is nearer than ends - length
    }
    let gr = (5.0f64.sqrt() - 1.0) / 2.0;
    let (mut x0, mut x1) = (0.0f64, 1.0f64);
    let mut low = 0.0f64;
    for _ in 0..=iters {
        let c = x1 - gr * (x1 - x0);
        let d = x0 + gr * (x1 - x0);
        let fc = box_dist(a, ab, c, lo, hi);
        let fd = box_dist(a, ab, d, lo, hi);
        if fc < fd {
            x1 = d;
        } else {
            x0 = c;
        }
        let best = fc.min(fd).min(ends);
        low = best - (x1 - x0) * seg_len;
        if best < limit {
            return true;
        }
        if !(low < limit) {
            return false;
        }
    }
    low.max(0.0) < limit
}
