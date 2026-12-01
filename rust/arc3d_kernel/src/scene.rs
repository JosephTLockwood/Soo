//! robot.RobotScene.collide for one posture at a time: forward kinematics, the links and the torch
//! as capsules, the [cell] boxes and the part as built. The reference is arc3d_krl/robot.py
//! (forward, torch_segments, forearm_segments, robot_segments, cell_hits, AsBuilt.link_segments,
//! AsBuilt.link_hits); every step here is the same step for a single posture.

use crate::geom::*;
use crate::grid::{band_points, Grid};
use std::sync::Arc;

pub const RIM_CHORDS: usize = 16;
pub const SLOT_BASE: u16 = 0;
pub const SLOT_UPPER: u16 = 1;
pub const SLOT_WRIST: u16 = 2;
pub const SLOT_FOREARM: u16 = 3;

#[derive(Clone, Copy)]
pub struct Capsule {
    pub a: V3,
    pub b: V3,
    pub r: f64,
}

#[derive(Clone, Copy)]
pub struct Seg {
    /// which link: base 0, upper arm 1, wrist 2, forearm capsule i 3 + i, then the torch: without
    /// capsules one slot, with them two per capsule (its rim, itself)
    pub slot: u16,
    pub a: V3,
    pub b: V3,
    pub r: f64,
    pub ok: bool,
}

pub struct CellBox {
    pub lo: V3,
    pub hi: V3,
    /// the box holds ROBROOT (the pedestal): the base standing on it is not a collision
    pub holds_root: bool,
}

pub struct Fk {
    pub p: [V3; 5],
    pub r6: M3,
    pub r3: M3,
}

pub struct Model {
    /// d1, a1, a2, a3, d4, d6
    pub dims: [f64; 6],
    pub joint_sign: [f64; 6],
    pub tool_off: V3,
    /// base, upper_arm, wrist, forearm, torch
    pub link_r: [f64; 5],
    pub forearm_caps: Vec<Capsule>,
    pub torch_caps: Vec<Capsule>,
    pub margin: f64,
    pub cell_tip_mm: f64,
    pub built_tip_mm: f64,
    pub box_iters: usize,
    pub boxes: Vec<CellBox>,
    pub work_rot: M3,
    pub work_off: V3,
    pub clearance: f64,
    pub step_mm: f64,
    pub step_per_radius: f64,
    pub ring: [(f64, f64); RIM_CHORDS + 1],
    pub rim_sag_factor: f64,
}

fn rz(t: f64) -> M3 {
    let (c, s) = (libm::cos(t), libm::sin(t));
    [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
}

fn ry(t: f64) -> M3 {
    let (c, s) = (libm::cos(t), libm::sin(t));
    [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]
}

fn rx(t: f64) -> M3 {
    let (c, s) = (libm::cos(t), libm::sin(t));
    [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]
}

fn col0(m: &M3) -> V3 {
    [m[0][0], m[1][0], m[2][0]]
}

pub struct Hit {
    pub slot: u16,
    pub gap: f64,
    /// program position (move) of the bead piece hit
    pub order: i64,
}

impl Model {
    pub fn new_ring() -> [(f64, f64); RIM_CHORDS + 1] {
        let mut ring = [(0.0, 0.0); RIM_CHORDS + 1];
        for (k, v) in ring.iter_mut().enumerate() {
            let ang = 2.0 * std::f64::consts::PI * (k as f64) / (RIM_CHORDS as f64);
            *v = (libm::cos(ang), libm::sin(ang));
        }
        ring
    }

    pub fn n_forearm(&self) -> usize {
        self.forearm_caps.len().max(1)
    }

    pub fn torch_slot(&self) -> u16 {
        SLOT_FOREARM + self.n_forearm() as u16
    }

    /// robot.forward
    pub fn forward(&self, joints_deg: &[f64]) -> Fk {
        let [d1, a1, a2, a3, d4, d6] = self.dims;
        let mut q = [0.0; 6];
        for j in 0..6 {
            q[j] = joints_deg[j] * (std::f64::consts::PI / 180.0) * self.joint_sign[j];
        }
        let r0 = rz(q[0]);
        let p2 = matvec(&r0, [a1, 0.0, d1]);
        let r2 = matmul(&r0, &ry(q[1]));
        let p3 = add(p2, matvec(&r2, [a2, 0.0, 0.0]));
        let r3 = matmul(&r0, &ry(q[1] + q[2]));
        let pw = add(p3, matvec(&r3, [d4, 0.0, a3]));
        let r6 = matmul(&matmul(&matmul(&r3, &rx(q[3])), &ry(q[4])), &rx(q[5]));
        let pf = add(pw, scale(col0(&r6), d6));
        Fk { p: [[0.0; 3], p2, p3, pw, pf], r6, r3 }
    }

    pub fn tcp(&self, fk: &Fk) -> V3 {
        add(fk.p[4], matvec(&fk.r6, self.tool_off))
    }

    /// robot.torch_segments (ROBROOT). The rim of a capsule is listed whether or not this posture
    /// has one (usable only where it has): the reference lists it when any posture of its batch has.
    fn torch_segments(&self, fk: &Fk, tcp: V3, exclude: f64, out: &mut Vec<Seg>) {
        let flange = fk.p[4];
        let slot0 = self.torch_slot();
        if self.torch_caps.is_empty() {
            let (a, b, ok) = clip_outside_sphere(flange, tcp, tcp, exclude);
            out.push(Seg { slot: slot0, a, b, r: self.link_r[4], ok });
            return;
        }
        for (ci, c) in self.torch_caps.iter().enumerate() {
            let a0 = add(flange, matvec(&fk.r6, c.a));
            let b0 = add(flange, matvec(&fk.r6, c.b));
            let (mut a, mut b, mut ok) = clip_outside_sphere(a0, b0, tcp, exclude);
            let (db, da) = (norm(sub(b, tcp)), norm(sub(a, tcp)));
            let near_b = db <= da;
            let reach = exclude + 2.0 * c.r;
            let cut_b = ok && near_b && db <= reach;
            let cut_a = ok && !near_b && da <= reach;
            let cut = cut_a || cut_b;
            let rim_slot = slot0 + 2 * ci as u16;
            if c.r > 0.0 {
                if cut {
                    let (end, other) = if cut_b { (b, a) } else { (a, b) };
                    let axis = sub(end, other);
                    let length = norm(axis);
                    let u = axis.map(|x| x / length.max(1e-12));
                    let short = sub(end, scale(u, c.r.min(length)));
                    if cut_a {
                        a = short;
                    }
                    if cut_b {
                        b = short;
                    }
                    ok = ok && !(length <= c.r);
                    let w = if u[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
                    let v1 = cross(u, w);
                    let n1 = norm(v1).max(1e-12);
                    let v1 = v1.map(|x| x / n1);
                    let v2 = cross(u, v1);
                    let sag = c.r * self.rim_sag_factor;
                    let point = |k: usize| {
                        let (co, si) = self.ring[k];
                        let mut p = [0.0; 3];
                        for i in 0..3 {
                            p[i] = end[i] + c.r * (co * v1[i] + si * v2[i]);
                        }
                        p
                    };
                    let mut prev = point(0);
                    for k in 0..RIM_CHORDS {
                        let next = point(k + 1);
                        out.push(Seg { slot: rim_slot, a: prev, b: next, r: sag, ok: true });
                        prev = next;
                    }
                }
            }
            out.push(Seg { slot: rim_slot + 1, a, b, r: c.r, ok });
        }
    }

    fn forearm_segments(&self, fk: &Fk, out: &mut Vec<Seg>) {
        if self.forearm_caps.is_empty() {
            out.push(Seg { slot: SLOT_FOREARM, a: fk.p[2], b: fk.p[3], r: self.link_r[3], ok: true });
            return;
        }
        for (i, c) in self.forearm_caps.iter().enumerate() {
            out.push(Seg {
                slot: SLOT_FOREARM + i as u16,
                a: add(fk.p[2], matvec(&fk.r3, c.a)),
                b: add(fk.p[2], matvec(&fk.r3, c.b)),
                r: c.r,
                ok: true,
            });
        }
    }

    /// robot.robot_segments: what the [cell] check tests, ROBROOT.
    pub fn cell_segments(&self, fk: &Fk, tcp: V3, out: &mut Vec<Seg>) {
        out.clear();
        out.push(Seg { slot: SLOT_BASE, a: fk.p[0], b: fk.p[1], r: self.link_r[0], ok: true });
        out.push(Seg { slot: SLOT_UPPER, a: fk.p[1], b: fk.p[2], r: self.link_r[1], ok: true });
        out.push(Seg { slot: SLOT_WRIST, a: fk.p[3], b: fk.p[4], r: self.link_r[2], ok: true });
        self.forearm_segments(fk, out);
        self.torch_segments(fk, tcp, self.cell_tip_mm, out);
    }

    fn to_work(&self, p: V3) -> V3 {
        add(matvec(&self.work_rot, p), self.work_off)
    }

    /// AsBuilt.link_segments: torch, wrist, forearm in the work frame.
    pub fn built_segments(&self, fk: &Fk, tcp: V3, out: &mut Vec<Seg>) {
        out.clear();
        self.torch_segments(fk, tcp, self.built_tip_mm, out);
        out.push(Seg { slot: SLOT_WRIST, a: fk.p[3], b: fk.p[4], r: self.link_r[2], ok: true });
        self.forearm_segments(fk, out);
        for s in out.iter_mut() {
            s.a = self.to_work(s.a);
            s.b = self.to_work(s.b);
        }
    }

    /// robot.cell_hits for one posture: the first box (in order), and for it the first link (in
    /// order), that comes within radius + margin. (slot, box).
    pub fn cell_hit(&self, segs: &[Seg]) -> Option<(u16, usize)> {
        for (bi, bx) in self.boxes.iter().enumerate() {
            for s in segs {
                if !s.ok || (bx.holds_root && s.slot == SLOT_BASE) {
                    continue;
                }
                let limit = s.r + self.margin;
                // the segment's bounding box, grown by its limit, must overlap the cell box
                let mut near = true;
                for i in 0..3 {
                    let lo = s.a[i].min(s.b[i]) - limit;
                    let hi = s.a[i].max(s.b[i]) + limit;
                    near &= lo <= bx.hi[i] && hi >= bx.lo[i];
                }
                if near && segment_box_within(s.a, s.b, bx.lo, bx.hi, limit, self.box_iters) {
                    return Some((s.slot, bi));
                }
            }
        }
        None
    }

    /// step and limit of AsBuilt.link_hits for a link of radius r
    pub fn built_limit(&self, r: f64) -> (f64, f64) {
        let step = self.step_mm.max(r / self.step_per_radius);
        (step, r + self.clearance + step / 2.0)
    }

    /// AsBuilt.link_hits for one posture at program position `order`, the highest bead before it
    /// at `top`: the link point nearest a bead deposited before (the first of equally near ones, in
    /// the reference's order: link by link, along each link). grids(limit) gives the coarse first
    /// look (if any) and the bead grid for that limit.
    pub fn built_hit<E>(&self, segs: &[Seg], order: i64, top: f64,
                        grids: &mut impl FnMut(f64) -> Result<Arc<(Option<Grid>, Grid)>, E>) -> Result<Option<Hit>, E> {
        let mut best: Option<Hit> = None;
        let mut err: Option<E> = None;
        let mut cached: Option<(f64, Arc<(Option<Grid>, Grid)>)> = None;
        for s in segs {
            if !s.ok {
                continue;
            }
            let (step, limit) = self.built_limit(s.r);
            let thr = top + limit;
            band_points(s.a, s.b, thr, step, |p| {
                if err.is_some() {
                    return;
                }
                if cached.as_ref().map_or(true, |(l, _)| *l != limit) {
                    match grids(limit) {
                        Ok(g) => cached = Some((limit, g)),
                        Err(e) => {
                            err = Some(e);
                            return;
                        }
                    }
                }
                let pair = &cached.as_ref().unwrap().1;
                if let Some(coarse) = &pair.0 {
                    if !coarse.any(p, order, limit) {
                        return;
                    }
                }
                if let Some((seg, d)) = pair.1.nearest(p, order, limit) {
                    let gap = d - s.r;
                    if best.as_ref().map_or(true, |h| gap < h.gap) {
                        best = Some(Hit { slot: s.slot, gap, order: pair.1.order[seg] });
                    }
                }
            });
            if let Some(e) = err {
                return Err(e);
            }
        }
        Ok(best)
    }
}
