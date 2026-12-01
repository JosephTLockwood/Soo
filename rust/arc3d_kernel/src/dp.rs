//! The dynamic programme of planner._Planner._solve: the cheapest sequence of states (posture
//! representations) along the columns (moves) of a chain, cost compared as (prim, sec). Only
//! + - * / abs min max ceil on the reference's own numbers, in its order, so the result is the
//! same to the bit (the torch turns between candidates, which need acos, come from the reference).

pub struct Consts {
    pub hard: f64,
    pub warn: f64,
    pub max_lin_turn: f64,
    pub max_weld_turn: f64,
    pub arrive: f64,
    pub sample_mm: f64,
    pub joint_flip: f64,
    pub ori_step: f64,
    pub w_motion: f64,
}

/// Every pair of one column's move, followed (planner follow_pairs): [na x nb] and [na x nb x 6].
pub struct Table<'a> {
    pub fine: &'a [bool],
    pub delta: &'a [f64],
    pub below: &'a [f64],
    pub above: &'a [f64],
}

pub struct Input<'a> {
    /// first state of each column, and one past the last
    pub s_bounds: &'a [i64],
    pub s_q: &'a [f64],     // states x 6
    pub s_cl: &'a [i64],    // candidate of each state, counted within its column
    pub s_hard: &'a [bool], // the state fails a hard limit
    pub s_sec: &'a [f64],
    pub prim0: &'a [f64], // the first column's states
    pub sec0: &'a [f64],
    pub sizes: &'a [i64], // candidates per column
    /// torch turn (deg) between the candidates of column k - 1 and k: [sizes[k-1] x sizes[k]] at turn_off[k]
    pub turn: &'a [f64],
    pub turn_off: &'a [i64],
    pub length: &'a [f64],   // per column: its move's length
    pub in_bead: &'a [bool], // per column: the move continues a bead
    pub vmax: &'a [f64],
    pub lo: &'a [f64],
    pub hi: &'a [f64],
}

pub struct Output {
    pub path: Vec<i64>, // state per column
    pub edge_bad: Vec<bool>,
    pub weld_turn: Vec<f64>,
    pub prim: f64,
    pub sec: f64,
}

pub fn solve(inp: &Input, tables: &[Option<Table>], c: &Consts) -> Output {
    let n_cols = inp.sizes.len();
    let n_states = inp.s_cl.len();
    let mut back = vec![0u32; n_states];
    let mut bad_in = vec![false; n_states];
    let mut turn_in = vec![0.0f64; n_states];
    let mut prim: Vec<f64> = inp.prim0.to_vec();
    let mut sec: Vec<f64> = inp.sec0.to_vec();
    let (mut prim_new, mut sec_new): (Vec<f64>, Vec<f64>) = (Vec::new(), Vec::new());
    for k in 1..n_cols {
        let (p0, p1) = (inp.s_bounds[k - 1] as usize, inp.s_bounds[k] as usize);
        let (b0, b1) = (p1, inp.s_bounds[k + 1] as usize);
        let nb = inp.sizes[k] as usize;
        let turn_blk = &inp.turn[inp.turn_off[k] as usize..];
        let len_samples = (inp.length[k] / c.sample_mm - 1e-9).ceil();
        let in_bead = inp.in_bead[k];
        let table = tables[k].as_ref();
        prim_new.clear();
        sec_new.clear();
        for s in b0..b1 {
            let qb = &inp.s_q[6 * s..6 * s + 6];
            let cb = inp.s_cl[s] as usize;
            // the reference: best = min of prim, then the first of the lowest sec among those
            let (mut best_p, mut best_s) = (f64::INFINITY, f64::INFINITY);
            let (mut arg, mut arg_hard, mut arg_turn) = (0usize, false, 0.0f64);
            for p in p0..p1 {
                let qa = &inp.s_q[6 * p..6 * p + 6];
                let ca = inp.s_cl[p] as usize;
                let mut big = 0.0f64;
                let mut e_sec = 0.0f64;
                for j in 0..6 {
                    let dq = (qb[j] - qa[j]).abs();
                    big = big.max(dq);
                    e_sec += dq / inp.vmax[j];
                }
                let e_sec = c.w_motion * e_sec;
                let turn = turn_blk[ca * nb + cb];
                let samples = 1.0f64.max(len_samples.max((turn / c.ori_step - 1e-9).ceil()));
                let mut e_hard = big > 180.0 || big / samples > c.joint_flip || turn > c.max_lin_turn;
                if let Some(t) = table {
                    let i = ca * nb + cb;
                    let mut joined = t.fine[i];
                    if joined {
                        let (d, lw, ab) = (&t.delta[6 * i..6 * i + 6], &t.below[6 * i..6 * i + 6], &t.above[6 * i..6 * i + 6]);
                        let mut off = 0.0f64;
                        for j in 0..6 {
                            off = off.max((qb[j] - qa[j] - d[j]).abs());
                            joined &= qa[j] + lw[j] >= inp.lo[j] && qa[j] + ab[j] <= inp.hi[j];
                        }
                        joined &= off < c.arrive;
                    }
                    e_hard |= !joined;
                }
                let weld = in_bead && turn > c.max_weld_turn;
                let tp = prim[p - p0] + (c.hard * (e_hard as u8 as f64) + c.warn * (weld as u8 as f64));
                if tp < best_p || (tp == best_p && sec[p - p0] + e_sec < best_s) {
                    best_p = tp;
                    best_s = sec[p - p0] + e_sec;
                    arg = p - p0;
                    arg_hard = e_hard;
                    arg_turn = if weld { turn } else { 0.0 };
                }
            }
            back[s] = arg as u32;
            bad_in[s] = arg_hard;
            turn_in[s] = arg_turn;
            prim_new.push(best_p + c.hard * (inp.s_hard[s] as u8 as f64));
            sec_new.push(best_s + inp.s_sec[s]);
        }
        std::mem::swap(&mut prim, &mut prim_new);
        std::mem::swap(&mut sec, &mut sec_new);
    }
    // the reference: lexsort((sec, prim))[0], the first of the lowest (prim, sec)
    let mut last = 0usize;
    for i in 1..prim.len() {
        if prim[i] < prim[last] || (prim[i] == prim[last] && sec[i] < sec[last]) {
            last = i;
        }
    }
    let mut out = Output {
        path: vec![0; n_cols],
        edge_bad: vec![false; n_cols],
        weld_turn: vec![0.0; n_cols],
        prim: prim[last],
        sec: sec[last],
    };
    for k in (0..n_cols).rev() {
        let s = inp.s_bounds[k] as usize + last;
        out.path[k] = s as i64;
        if k > 0 {
            out.edge_bad[k] = bad_in[s];
            out.weld_turn[k] = turn_in[s];
            last = back[s] as usize;
        }
    }
    out
}
