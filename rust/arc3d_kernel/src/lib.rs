//! arc3d_kernel: the hot loops of Soo's posture planner (arc3d_krl.planner / arc3d_krl.robot).
//! Python keeps the orchestration and stays the reference implementation; arc3d_krl/kernel.py
//! decides whether this module is used. See docs/ARCHITECTURE.md, "The Rust kernel".

mod dp;
mod geom;
mod grid;
mod scene;

use geom::V3;
use grid::Grid;
use numpy::{PyArray1, PyArray2, PyReadonlyArray1, PyReadonlyArray2, PyReadonlyArray3, PyUntypedArrayMethods};
use pyo3::exceptions::{PyIndexError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::PyDict;
use scene::{Capsule, CellBox, Model, Seg, RIM_CHORDS};
use std::collections::HashMap;
use std::sync::Arc;

/// Changes whenever a function's arguments or meaning change: kernel.py refuses another version.
const API_VERSION: u32 = 2;

/// Every float the kernel reads must be finite: NaN compares false, so a NaN joint would read as
/// "no collision" (numpy's reference raises or flags it instead). Refused, never passed.
fn finite(what: &str, xs: &[f64]) -> PyResult<()> {
    match xs.iter().position(|x| !x.is_finite()) {
        None => Ok(()),
        Some(i) => Err(PyValueError::new_err(format!("{what}: entry {i} is {} (not finite)", xs[i]))),
    }
}

fn rows3(x: &PyReadonlyArray2<f64>) -> PyResult<Vec<V3>> {
    let s = x.as_slice()?;
    if x.shape()[1] != 3 {
        return Err(PyValueError::new_err("expected an (N, 3) array"));
    }
    Ok(s.chunks_exact(3).map(|c| [c[0], c[1], c[2]]).collect())
}

type GridArrays<'py> = (
    PyReadonlyArray2<'py, f64>, // a
    PyReadonlyArray2<'py, f64>, // u
    PyReadonlyArray2<'py, f64>, // v
    PyReadonlyArray1<'py, f64>, // len
    PyReadonlyArray1<'py, i64>, // order
    f64,                        // r
    f64,                        // half_flat
    f64,                        // cell
    PyReadonlyArray1<'py, i64>, // keys (sorted)
    PyReadonlyArray1<'py, i64>, // seg
);

fn grid_from(obj: &Bound<'_, PyAny>) -> PyResult<Grid> {
    let (a, u, v, len, order, r, half_flat, cell, keys, seg): GridArrays = obj.extract()?;
    let (a, u, v) = (rows3(&a)?, rows3(&u)?, rows3(&v)?);
    let (len, order, keys, seg) = (len.as_slice()?, order.as_slice()?, keys.as_slice()?, seg.as_slice()?);
    let n = a.len();
    let bad = |what: &str| Err(PyValueError::new_err(format!("bead grid: {what}")));
    if u.len() != n || v.len() != n || len.len() != n || order.len() != n {
        return bad("a, u, v, len and order of different lengths");
    }
    if keys.len() != seg.len() || keys.windows(2).any(|w| w[0] > w[1]) {
        return bad("keys and seg of different lengths, or keys not sorted");
    }
    if seg.iter().any(|&s| s < 0 || s as usize >= n) {
        return bad("a segment index outside the segments");
    }
    for (what, x) in [("a", &a), ("u", &u), ("v", &v)] {
        finite(&format!("bead grid {what}"), x.as_flattened())?;
    }
    finite("bead grid len", len)?;
    finite("bead grid r, half_flat, cell", &[r, half_flat, cell])?;
    if cell <= 0.0 {
        return bad("cell size not positive");
    }
    Ok(Grid::new(a, u, v, len.to_vec(), order.to_vec(), r, half_flat, cell, keys, seg))
}

type GridPair = Arc<(Option<Grid>, Grid)>;

fn fetch_grids(py: Python<'_>, grid_fn: &Option<Py<PyAny>>, cache: &mut HashMap<u64, GridPair>, limit: f64) -> PyResult<GridPair> {
    if let Some(g) = cache.get(&limit.to_bits()) {
        return Ok(g.clone());
    }
    let f = grid_fn.as_ref().ok_or_else(|| PyValueError::new_err("no bead grids were given"))?;
    let res = f.bind(py).call1((limit,))?;
    let (coarse, fine): (Option<Bound<'_, PyAny>>, Bound<'_, PyAny>) = res.extract()?;
    let pair = Arc::new((coarse.as_ref().map(grid_from).transpose()?, grid_from(&fine)?));
    cache.insert(limit.to_bits(), pair.clone());
    Ok(pair)
}

type HitArrays<'py> = (
    Bound<'py, PyArray1<bool>>, // hit
    Bound<'py, PyArray1<i32>>,  // slot of the link (-1: no hit)
    Bound<'py, PyArray1<i32>>,  // [cell] box (-1: none, or the part as built)
    Bound<'py, PyArray1<f64>>,  // as-built: gap between link and bead surface, mm
    Bound<'py, PyArray1<i64>>,  // as-built: program position (move) that deposited the bead
);

struct Hits {
    hit: Vec<bool>,
    slot: Vec<i32>,
    cell_box: Vec<i32>,
    gap: Vec<f64>,
    order: Vec<i64>,
}

impl Hits {
    fn new(n: usize) -> Hits {
        Hits { hit: vec![false; n], slot: vec![-1; n], cell_box: vec![-1; n], gap: vec![f64::NAN; n], order: vec![-1; n] }
    }
    fn into_py(self, py: Python<'_>) -> HitArrays<'_> {
        (PyArray1::from_vec(py, self.hit), PyArray1::from_vec(py, self.slot), PyArray1::from_vec(py, self.cell_box),
         PyArray1::from_vec(py, self.gap), PyArray1::from_vec(py, self.order))
    }
}

/// What robot.RobotScene tests postures against, built once per program.
#[pyclass]
struct Scene {
    m: Model,
    top_before: Vec<f64>,
    has_built: bool,
    grid_fn: Option<Py<PyAny>>,
    grids: HashMap<u64, GridPair>,
    segs: Vec<Seg>,
}

fn capsules(v: Vec<(V3, V3, f64)>) -> Vec<Capsule> {
    v.into_iter().map(|(a, b, r)| Capsule { a, b, r }).collect()
}

fn top_of(top_before: &[f64], mv: i64) -> PyResult<f64> {
    usize::try_from(mv).ok().and_then(|i| top_before.get(i).copied())
        .ok_or_else(|| PyIndexError::new_err(format!("program position {mv} is outside the path")))
}

/// Segments given as flat arrays, posture by posture (tests: the reference's own segments).
struct Given {
    start: Vec<usize>, // first segment of each posture, and one past the last
    segs: Vec<Seg>,
}

#[allow(clippy::too_many_arguments)]
fn given(n: usize, pose: PyReadonlyArray1<i64>, slot: PyReadonlyArray1<i64>, a: PyReadonlyArray2<f64>, b: PyReadonlyArray2<f64>,
         r: PyReadonlyArray1<f64>, ok: PyReadonlyArray1<bool>) -> PyResult<Given> {
    let (pose, slot, r, ok) = (pose.as_slice()?, slot.as_slice()?, r.as_slice()?, ok.as_slice()?);
    let (a, b) = (rows3(&a)?, rows3(&b)?);
    finite("segment a", a.as_flattened())?;
    finite("segment b", b.as_flattened())?;
    finite("segment radius", r)?;
    let k = pose.len();
    if [slot.len(), r.len(), ok.len(), a.len(), b.len()].iter().any(|&l| l != k) {
        return Err(PyValueError::new_err("segment arrays of different lengths"));
    }
    if pose.windows(2).any(|w| w[0] > w[1]) || pose.iter().any(|&p| p < 0 || p as usize >= n) {
        return Err(PyValueError::new_err("segments must be ordered by posture, 0..n"));
    }
    let mut start = vec![0usize; n + 1];
    for &p in pose {
        start[p as usize + 1] += 1;
    }
    for i in 0..n {
        start[i + 1] += start[i];
    }
    let segs = (0..k).map(|i| Seg { slot: slot[i] as u16, a: a[i], b: b[i], r: r[i], ok: ok[i] }).collect();
    Ok(Given { start, segs })
}

#[pymethods]
impl Scene {
    #[new]
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (*, dims, joint_sign, tool_off, link_radius, forearm_capsules, torch_capsules, margin, cell_tip_mm,
                        built_tip_mm, box_iters, rim_chords, boxes, work_rot, work_off, clearance, step_mm, step_per_radius,
                        top_before=None, grid_fn=None))]
    fn new(dims: [f64; 6], joint_sign: [f64; 6], tool_off: V3, link_radius: [f64; 5], forearm_capsules: Vec<(V3, V3, f64)>,
           torch_capsules: Vec<(V3, V3, f64)>, margin: f64, cell_tip_mm: f64, built_tip_mm: f64, box_iters: usize,
           rim_chords: usize, boxes: Vec<(V3, V3)>, work_rot: [[f64; 3]; 3], work_off: V3, clearance: f64, step_mm: f64,
           step_per_radius: f64, top_before: Option<Vec<f64>>, grid_fn: Option<Py<PyAny>>) -> PyResult<Self> {
        if rim_chords != RIM_CHORDS {
            return Err(PyValueError::new_err(format!("the kernel is built for {RIM_CHORDS} rim chords, not {rim_chords}")));
        }
        let boxes = boxes.into_iter().map(|(lo, hi)| CellBox {
            lo,
            hi,
            holds_root: (0..3).all(|i| lo[i] - margin <= 0.0) && (0..3).all(|i| 0.0 <= hi[i] + margin),
        }).collect();
        let m = Model {
            dims, joint_sign, tool_off, link_r: link_radius,
            forearm_caps: capsules(forearm_capsules), torch_caps: capsules(torch_capsules),
            margin, cell_tip_mm, built_tip_mm, box_iters, boxes, work_rot, work_off, clearance, step_mm, step_per_radius,
            ring: Model::new_ring(),
            rim_sag_factor: 1.0 - libm::cos(std::f64::consts::PI / RIM_CHORDS as f64),
        };
        Ok(Scene { m, has_built: top_before.is_some(), top_before: top_before.unwrap_or_default(), grid_fn,
                   grids: HashMap::new(), segs: Vec::new() })
    }

    /// RobotScene.collide: postures q (N,6) at program positions move_of (N,) against the [cell]
    /// (cell=True) and the part built before that position (built=True; not for a posture the
    /// cell already stops).
    fn collide<'py>(&mut self, py: Python<'py>, q: PyReadonlyArray2<'py, f64>, move_of: PyReadonlyArray1<'py, i64>, cell: bool,
                    built: bool) -> PyResult<HitArrays<'py>> {
        let qs = q.as_slice()?;
        let mv = move_of.as_slice()?;
        if q.shape()[1] != 6 || mv.len() != q.shape()[0] {
            return Err(PyValueError::new_err("expected q (N, 6) and move_of (N,)"));
        }
        finite("joints q", qs)?;
        if built && self.has_built {
            for &p in mv {
                top_of(&self.top_before, p)?; // every position, not only those the cell test lets through
            }
        }
        let Scene { m, top_before, has_built, grid_fn, grids, segs } = self;
        let mut out = Hits::new(mv.len());
        let mut get = |limit: f64| fetch_grids(py, grid_fn, grids, limit);
        for i in 0..mv.len() {
            let fk = m.forward(&qs[6 * i..6 * i + 6]);
            let tcp = m.tcp(&fk);
            if cell && !m.boxes.is_empty() {
                m.cell_segments(&fk, tcp, segs);
                if let Some((slot, bx)) = m.cell_hit(segs) {
                    (out.hit[i], out.slot[i], out.cell_box[i]) = (true, slot as i32, bx as i32);
                    continue;
                }
            }
            if built && *has_built {
                let top = top_of(top_before, mv[i])?;
                if top > f64::NEG_INFINITY {
                    m.built_segments(&fk, tcp, segs);
                    if let Some(h) = m.built_hit(segs, mv[i], top, &mut get)? {
                        (out.hit[i], out.slot[i], out.gap[i], out.order[i]) = (true, h.slot as i32, h.gap, h.order);
                    }
                }
            }
        }
        Ok(out.into_py(py))
    }

    /// The segments the kernel tests for postures q, for comparing with the reference:
    /// (posture, slot, a, b, radius, usable), posture by posture; built=False the [cell] set
    /// (ROBROOT), True the as-built set (work frame).
    #[allow(clippy::type_complexity)]
    fn segments<'py>(&self, py: Python<'py>, q: PyReadonlyArray2<'py, f64>, built: bool)
        -> PyResult<(Bound<'py, PyArray1<i64>>, Bound<'py, PyArray1<i64>>, Bound<'py, PyArray2<f64>>, Bound<'py, PyArray2<f64>>,
                     Bound<'py, PyArray1<f64>>, Bound<'py, PyArray1<bool>>)> {
        let qs = q.as_slice()?;
        finite("joints q", qs)?;
        let (mut pose, mut slot, mut a, mut b, mut r, mut ok) = (vec![], vec![], vec![], vec![], vec![], vec![]);
        let mut segs = Vec::new();
        for i in 0..q.shape()[0] {
            let fk = self.m.forward(&qs[6 * i..6 * i + 6]);
            let tcp = self.m.tcp(&fk);
            if built {
                self.m.built_segments(&fk, tcp, &mut segs);
            } else {
                self.m.cell_segments(&fk, tcp, &mut segs);
            }
            for s in &segs {
                pose.push(i as i64);
                slot.push(s.slot as i64);
                a.push(s.a.to_vec());
                b.push(s.b.to_vec());
                r.push(s.r);
                ok.push(s.ok);
            }
        }
        let arr = |v: Vec<Vec<f64>>| -> PyResult<Bound<'py, PyArray2<f64>>> {
            if v.is_empty() {
                return Ok(PyArray2::zeros(py, [0, 3], false));
            }
            PyArray2::from_vec2(py, &v).map_err(|e| PyValueError::new_err(e.to_string()))
        };
        Ok((PyArray1::from_vec(py, pose), PyArray1::from_vec(py, slot), arr(a)?, arr(b)?, PyArray1::from_vec(py, r),
            PyArray1::from_vec(py, ok)))
    }

    /// robot.cell_hits on segments that are given (n postures; arrays ordered by posture).
    #[allow(clippy::too_many_arguments)]
    fn cell_hits_given<'py>(&self, py: Python<'py>, n: usize, pose: PyReadonlyArray1<'py, i64>, slot: PyReadonlyArray1<'py, i64>,
                            a: PyReadonlyArray2<'py, f64>, b: PyReadonlyArray2<'py, f64>, r: PyReadonlyArray1<'py, f64>,
                            ok: PyReadonlyArray1<'py, bool>) -> PyResult<HitArrays<'py>> {
        let g = given(n, pose, slot, a, b, r, ok)?;
        let mut out = Hits::new(n);
        for i in 0..n {
            if let Some((slot, bx)) = self.m.cell_hit(&g.segs[g.start[i]..g.start[i + 1]]) {
                (out.hit[i], out.slot[i], out.cell_box[i]) = (true, slot as i32, bx as i32);
            }
        }
        Ok(out.into_py(py))
    }

    /// AsBuilt.link_hits on segments that are given (work frame; arrays ordered by posture).
    #[allow(clippy::too_many_arguments)]
    fn built_hits_given<'py>(&mut self, py: Python<'py>, move_of: PyReadonlyArray1<'py, i64>, pose: PyReadonlyArray1<'py, i64>,
                             slot: PyReadonlyArray1<'py, i64>, a: PyReadonlyArray2<'py, f64>, b: PyReadonlyArray2<'py, f64>,
                             r: PyReadonlyArray1<'py, f64>, ok: PyReadonlyArray1<'py, bool>) -> PyResult<HitArrays<'py>> {
        let mv = move_of.as_slice()?;
        let g = given(mv.len(), pose, slot, a, b, r, ok)?;
        let Scene { m, top_before, grid_fn, grids, .. } = self;
        let mut out = Hits::new(mv.len());
        let mut get = |limit: f64| fetch_grids(py, grid_fn, grids, limit);
        for i in 0..mv.len() {
            let top = top_of(top_before, mv[i])?;
            if top > f64::NEG_INFINITY {
                if let Some(h) = m.built_hit(&g.segs[g.start[i]..g.start[i + 1]], mv[i], top, &mut get)? {
                    (out.hit[i], out.slot[i], out.gap[i], out.order[i]) = (true, h.slot as i32, h.gap, h.order);
                }
            }
        }
        Ok(out.into_py(py))
    }
}

/// robot.segment_box_within: segments a-b (K,3) within `limit` of the box lo-hi.
#[pyfunction]
fn segment_box_within<'py>(py: Python<'py>, a: PyReadonlyArray2<'py, f64>, b: PyReadonlyArray2<'py, f64>, lo: V3, hi: V3, limit: f64,
                           iters: usize) -> PyResult<Bound<'py, PyArray1<bool>>> {
    let (a, b) = (rows3(&a)?, rows3(&b)?);
    finite("segment a", a.as_flattened())?;
    finite("segment b", b.as_flattened())?;
    finite("box and limit", &[lo[0], lo[1], lo[2], hi[0], hi[1], hi[2], limit])?;
    if a.len() != b.len() {
        return Err(PyValueError::new_err("a and b of different lengths"));
    }
    Ok(PyArray1::from_vec(py, a.iter().zip(&b).map(|(&a, &b)| geom::segment_box_within(a, b, lo, hi, limit, iters)).collect()))
}

type TableArrays<'py> = (PyReadonlyArray2<'py, bool>, PyReadonlyArray3<'py, f64>, PyReadonlyArray3<'py, f64>, PyReadonlyArray3<'py, f64>);

/// The dynamic programme of planner._solve (dp.rs). consts: HARD, WARN, MAX_LIN_TURN_DEG,
/// MAX_WELD_TURN_DEG, ARRIVE_DEG, SAMPLE_MM, JOINT_FLIP_DEG, the torch turn per sample, W_MOTION.
/// Returns (state per column, edge_bad, weld_turn, prim, sec).
#[pyfunction]
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn chain_dp<'py>(py: Python<'py>, s_bounds: PyReadonlyArray1<'py, i64>, s_q: PyReadonlyArray2<'py, f64>, s_cl: PyReadonlyArray1<'py, i64>,
                 s_hard: PyReadonlyArray1<'py, bool>, s_sec: PyReadonlyArray1<'py, f64>, prim0: PyReadonlyArray1<'py, f64>,
                 sec0: PyReadonlyArray1<'py, f64>, sizes: PyReadonlyArray1<'py, i64>, turn: PyReadonlyArray1<'py, f64>,
                 turn_off: PyReadonlyArray1<'py, i64>, length: PyReadonlyArray1<'py, f64>, in_bead: PyReadonlyArray1<'py, bool>,
                 vmax: PyReadonlyArray1<'py, f64>, lo: PyReadonlyArray1<'py, f64>, hi: PyReadonlyArray1<'py, f64>,
                 tables: &Bound<'py, PyDict>, consts: [f64; 9])
    -> PyResult<(Bound<'py, PyArray1<i64>>, Bound<'py, PyArray1<bool>>, Bound<'py, PyArray1<f64>>, f64, f64)> {
    let inp = dp::Input {
        s_bounds: s_bounds.as_slice()?, s_q: s_q.as_slice()?, s_cl: s_cl.as_slice()?, s_hard: s_hard.as_slice()?,
        s_sec: s_sec.as_slice()?, prim0: prim0.as_slice()?, sec0: sec0.as_slice()?, sizes: sizes.as_slice()?,
        turn: turn.as_slice()?, turn_off: turn_off.as_slice()?, length: length.as_slice()?, in_bead: in_bead.as_slice()?,
        vmax: vmax.as_slice()?, lo: lo.as_slice()?, hi: hi.as_slice()?,
    };
    for (what, xs) in [("s_q", inp.s_q), ("s_sec", inp.s_sec), ("prim0", inp.prim0), ("sec0", inp.sec0), ("turn", inp.turn),
                       ("length", inp.length), ("vmax", inp.vmax), ("lo", inp.lo), ("hi", inp.hi), ("consts", &consts[..])] {
        finite(&format!("chain_dp {what}"), xs)?;
    }
    let n_cols = inp.sizes.len();
    let n_states = inp.s_cl.len();
    let bad = |what: &str| Err(PyValueError::new_err(format!("chain_dp: {what}")));
    if n_cols == 0 || inp.s_bounds.len() != n_cols + 1 || inp.s_bounds[0] != 0 || inp.s_bounds[n_cols] as usize != n_states
        || inp.s_bounds.windows(2).any(|w| w[1] <= w[0]) {
        return bad("s_bounds does not cut the states into columns with at least one state each");
    }
    if inp.s_q.len() != 6 * n_states || s_q.shape()[1] != 6 || inp.s_hard.len() != n_states || inp.s_sec.len() != n_states {
        return bad("state arrays of different lengths");
    }
    let first = inp.s_bounds[1] as usize;
    if inp.prim0.len() != first || inp.sec0.len() != first {
        return bad("prim0 / sec0 do not match the first column");
    }
    if [inp.turn_off.len(), inp.length.len(), inp.in_bead.len()].iter().any(|&l| l != n_cols)
        || [inp.vmax.len(), inp.lo.len(), inp.hi.len()].iter().any(|&l| l != 6) {
        return bad("column or joint arrays of the wrong length");
    }
    for k in 0..n_cols {
        let (a, b) = (inp.s_bounds[k] as usize, inp.s_bounds[k + 1] as usize);
        if inp.sizes[k] <= 0 || inp.s_cl[a..b].iter().any(|&c| c < 0 || c >= inp.sizes[k]) {
            return bad("a state's candidate is outside its column");
        }
        if k > 0 && (inp.turn_off[k] < 0 || (inp.turn_off[k] + inp.sizes[k - 1] * inp.sizes[k]) as usize > inp.turn.len()) {
            return bad("the turn table is too short");
        }
    }
    let mut held: Vec<(usize, TableArrays<'py>)> = Vec::new();
    for (k, v) in tables.iter() {
        let k: usize = k.extract()?;
        let t: TableArrays<'py> = v.extract()?;
        if k == 0 || k >= n_cols {
            return bad("a table for a column that has no move into it");
        }
        let pairs = (inp.sizes[k - 1] * inp.sizes[k]) as usize;
        for x in [&t.1, &t.2, &t.3] {
            finite("chain_dp table", x.as_slice()?)?;
        }
        if t.0.as_slice()?.len() != pairs || [&t.1, &t.2, &t.3].iter().any(|x| x.as_slice().map_or(true, |s| s.len() != 6 * pairs)) {
            return bad("a table of the wrong shape");
        }
        held.push((k, t));
    }
    let mut tabs: Vec<Option<dp::Table>> = (0..n_cols).map(|_| None).collect();
    for (k, t) in &held {
        tabs[*k] = Some(dp::Table { fine: t.0.as_slice()?, delta: t.1.as_slice()?, below: t.2.as_slice()?, above: t.3.as_slice()? });
    }
    let c = dp::Consts {
        hard: consts[0], warn: consts[1], max_lin_turn: consts[2], max_weld_turn: consts[3], arrive: consts[4],
        sample_mm: consts[5], joint_flip: consts[6], ori_step: consts[7], w_motion: consts[8],
    };
    let out = dp::solve(&inp, &tabs, &c);
    Ok((PyArray1::from_vec(py, out.path), PyArray1::from_vec(py, out.edge_bad), PyArray1::from_vec(py, out.weld_turn),
        out.prim, out.sec))
}

/// For tests of the error path only: a Rust panic, as a bug in the kernel would raise it.
#[pyfunction]
fn _panic_for_test(msg: &str) {
    panic!("{msg}");
}

#[pymodule]
fn arc3d_kernel(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add("API_VERSION", API_VERSION)?;
    // build.rs: the hash of the source this module was built from (kernel.py checks it)
    m.add("SOURCE_HASH", env!("ARC3D_KERNEL_SOURCE"))?;
    m.add_function(wrap_pyfunction!(_panic_for_test, m)?)?;
    m.add_class::<Scene>()?;
    m.add_function(wrap_pyfunction!(segment_box_within, m)?)?;
    m.add_function(wrap_pyfunction!(chain_dp, m)?)?;
    Ok(())
}
