import { CameraControls, Grid, Html } from "@react-three/drei";
import { useThree } from "@react-three/fiber";
import { useEffect, useMemo, useRef, type ElementRef } from "react";
import * as THREE from "three";
import { LineMaterial } from "three/examples/jsm/lines/LineMaterial.js";
import { LineSegments2 } from "three/examples/jsm/lines/LineSegments2.js";
import { LineSegmentsGeometry } from "three/examples/jsm/lines/LineSegmentsGeometry.js";
import type { Bounds, ProgramView, Vec3 } from "@/api/types";
import {
  buildPathGeometry,
  eventPoints,
  fitView,
  layerVisible,
  moveVisibleAt,
  movesOfBead,
  pickSegment,
  segmentsForMoves,
  boundsOfPoints,
  unionBounds,
  type PathFilter,
} from "@/lib/geometry";
import { derive, select, setTab, useApp } from "@/store/app";
import { setPlaybackIndex, setPlaying, usePlayback } from "@/store/playback";
import { nearestSampleForMove } from "@/lib/robot";
import { CellBoxes, PlaybackDriver } from "./Robot";
import { CellMesh, RobotBody } from "./RobotMeshes";
import { robotDrawn } from "@/lib/preview";
import { useHover } from "./hover";
import { dotTexture, ringTexture, tokenColor, tokenNumber } from "./three-utils";
import { LINE_WIDTHS } from "@/theme";
import { heatColors, overhangByLine, toolAxisTicks } from "@/lib/overhang";

export const UP = new THREE.Vector3(0, 0, 1);

function usePalette() {
  const theme = useApp((s) => s.theme);
  return useMemo(() => {
    void theme; // tokens change with the theme
    return {
      weld: tokenColor("weld"),
      travel: tokenColor("travel"),
      rapid: tokenColor("rapid"),
      on: tokenColor("on"),
      off: tokenColor("off"),
      select: tokenColor("select"),
      accent: tokenColor("accent"),
      fg: tokenColor("fg"),
      faint: tokenColor("faint"),
      gridCell: tokenColor("vp-grid-cell"),
      gridSection: tokenColor("vp-grid-section"),
      table: tokenColor("vp-table"),
      tableAlpha: tokenNumber("vp-table-alpha", 0.1),
      volume: tokenColor("vp-volume"),
      lines: LINE_WIDTHS[theme],
    };
  }, [theme]);
}

/** Fat screen-space line segments (one draw call for any number of segments). */
function FatSegments({
  positions,
  colors,
  color,
  width,
  opacity = 1,
  depthTest = true,
  renderOrder = 0,
  objRef,
}: {
  objRef?: React.MutableRefObject<LineSegments2 | null>;
  positions: Float32Array;
  colors?: Float32Array | null;
  color: THREE.Color;
  width: number;
  opacity?: number;
  depthTest?: boolean;
  renderOrder?: number;
}) {
  const size = useThree((s) => s.size);
  const obj = useMemo(() => {
    const g = new LineSegmentsGeometry();
    g.setPositions(positions);
    if (colors) g.setColors(colors);
    const m = new LineMaterial({ linewidth: width, vertexColors: !!colors, worldUnits: false });
    const l = new LineSegments2(g, m);
    l.frustumCulled = false;
    return l;
  }, [positions, colors]);
  useEffect(() => () => {
    obj.geometry.dispose();
    obj.material.dispose();
  }, [obj]);
  if (objRef) objRef.current = obj;
  const m = obj.material;
  m.color.copy(color);
  m.linewidth = width;
  m.opacity = opacity;
  m.transparent = opacity < 1 || !depthTest;
  m.depthTest = depthTest;
  m.depthWrite = depthTest;
  m.resolution.set(size.width, size.height);
  obj.renderOrder = renderOrder;
  return <primitive object={obj} />;
}

function DashedSegments({ positions, color, opacity = 0.8 }: { positions: Float32Array; color: THREE.Color; opacity?: number }) {
  const obj = useMemo(() => {
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.BufferAttribute(positions, 3));
    const m = new THREE.LineDashedMaterial({ dashSize: 2.5, gapSize: 2, transparent: true });
    const l = new THREE.LineSegments(g, m);
    l.computeLineDistances();
    l.frustumCulled = false;
    return l;
  }, [positions]);
  useEffect(() => () => {
    obj.geometry.dispose();
    obj.material.dispose();
  }, [obj]);
  obj.material.color.copy(color);
  obj.material.opacity = opacity;
  return <primitive object={obj} />;
}

function EventMarkers({ program, filter }: { program: ProgramView; filter: PathFilter }) {
  const pal = usePalette();
  const d = derive(program);
  // On = green ring, off = red dot, as two layers with the ring on top: a closed-loop bead
  // (start point = end point) shows both instead of the off marker hiding the on marker.
  const [onGeom, offGeom, crowded] = useMemo(() => {
    const pts = eventPoints(program.moves, program.events, d.eff).filter((p) => layerVisible(p.layer, filter));
    const build = (kind: "deposit_on" | "deposit_off") => {
      const sel = pts.filter((p) => p.kind === kind);
      const pos = new Float32Array(sel.length * 3);
      sel.forEach((p, i) => pos.set(p.pos, i * 3));
      const g = new THREE.BufferGeometry();
      g.setAttribute("position", new THREE.BufferAttribute(pos, 3));
      return g;
    };
    // A few markers draw on top of everything; many would turn into noise, so they get depth-tested.
    return [build("deposit_on"), build("deposit_off"), pts.length > 80] as const;
  }, [program, d.eff, filter]);
  useEffect(
    () => () => {
      onGeom.dispose();
      offGeom.dispose();
    },
    [onGeom, offGeom],
  );
  const order = crowded ? 3 : 6;
  return (
    <>
      <points geometry={offGeom} renderOrder={order} frustumCulled={false}>
        <pointsMaterial
          size={9}
          sizeAttenuation={false}
          color={pal.off}
          map={dotTexture()}
          alphaTest={0.4}
          transparent
          depthTest={crowded}
        />
      </points>
      <points geometry={onGeom} renderOrder={order + 1} frustumCulled={false}>
        <pointsMaterial
          size={17}
          sizeAttenuation={false}
          color={pal.on}
          map={ringTexture()}
          alphaTest={0.4}
          transparent
          depthTest={crowded}
        />
      </points>
    </>
  );
}

/** Number of segments whose move id is <= `move` (moveIds are in path order). */
function countUpTo(moveIds: Int32Array, move: number): number {
  let lo = 0, hi = moveIds.length;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (moveIds[mid] <= move) lo = mid + 1;
    else hi = mid;
  }
  return lo;
}

function PathLines({ program, filter, grow }: { program: ProgramView; filter: PathFilter; grow: boolean }) {
  const pal = usePalette();
  const d = derive(program);
  const ahead = useApp((s) => s.view.ahead);
  const invalidate = useThree((s) => s.invalidate);
  const weldRef = useRef<LineSegments2 | null>(null);
  const plate = useApp((s) => s.session?.plate);
  const overhang = plate?.overhang; // the same table while the slice is the same, whatever else the session changes
  const heat = useApp((s) => s.view.heatMap) && !!overhang?.length;
  const geo = useMemo(() => {
    const zr = program.bounds ? { min: program.bounds.min[2], max: program.bounds.max[2] } : undefined;
    return buildPathGeometry(program.moves, d.eff, filter, zr);
  }, [program, d.eff, filter]);
  // overhang heat map: the weld segments take the slicer's per-line colours (material colour white)
  const heatCols = useMemo(
    () => (heat ? heatColors(geo.weld.moveIds, program.moves, overhangByLine(overhang)) : null),
    [heat, geo, program, overhang],
  );
  useEffect(() => {
    useHover.getState().setPickSet(geo.pick);
  }, [geo]);
  // the part "grows" with playback: beads deposited up to the current sample are solid
  useEffect(() => {
    const apply = (index: number) => {
      const obj = weldRef.current;
      if (!obj) return;
      const g = obj.geometry as LineSegmentsGeometry & { instanceCount: number };
      const move = program.robot?.samples.moveOf(index) ?? -1;
      g.instanceCount = grow && move >= 0 ? countUpTo(geo.weld.moveIds, move) : geo.weld.count;
      invalidate();
    };
    apply(usePlayback.getState().index);
    return usePlayback.subscribe((st, prev) => {
      if (st.index !== prev.index) apply(st.index);
    });
  }, [geo, grow, program, invalidate]);
  return (
    <group>
      {geo.rapid.count > 0 && <DashedSegments positions={geo.rapid.positions} color={pal.rapid} opacity={0.85} />}
      {geo.travel.count > 0 && <FatSegments positions={geo.travel.positions} color={pal.travel} width={pal.lines.travel} renderOrder={1} />}
      {geo.weld.count > 0 && grow && ahead === "faint" && (
        <FatSegments positions={geo.weld.positions} color={pal.weld} width={pal.lines.weld * 0.6} opacity={0.16} renderOrder={1} />
      )}
      {geo.weld.count > 0 && (
        <FatSegments
          objRef={weldRef}
          positions={geo.weld.positions}
          colors={heatCols ?? geo.weld.shades}
          color={heatCols ? WHITE : pal.weld}
          width={pal.lines.weld}
          renderOrder={2}
        />
      )}
    </group>
  );
}

const WHITE = new THREE.Color(1, 1, 1);

/** A short tick along the tool axis (wire tip up the torch) on weld moves that have one (TX TY TZ). */
function ToolAxisTicks({ program, filter, size }: { program: ProgramView; filter: PathFilter; size: number }) {
  const pal = usePalette();
  const d = derive(program);
  const pos = useMemo(
    () => toolAxisTicks(program.moves, (id) => moveVisibleAt(program.moves, id, d.eff[id], filter), size),
    [program, d.eff, filter, size],
  );
  if (!pos.length) return null;
  return <FatSegments positions={pos} color={pal.accent} width={1.2} opacity={0.85} renderOrder={3} />;
}

/** The bead a collision on the current playback move hits, drawn in the error colour. */
function HitBead({ program }: { program: ProgramView }) {
  const pal = usePalette();
  const d = derive(program);
  const bead = usePlayback((st) => {
    return d.robot.collisionBeadByMove.get(program.robot?.samples.moveOf(st.index) ?? -1) ?? null;
  });
  const pos = useMemo(() => {
    if (bead == null) return null;
    return segmentsForMoves(program.moves, movesOfBead(program.moves, bead));
  }, [program, bead]);
  if (!pos || !pos.length) return null;
  return <FatSegments positions={pos} color={pal.off} width={pal.lines.weld + 2.5} depthTest={false} renderOrder={9} />;
}

function Highlights({ program }: { program: ProgramView }) {
  const pal = usePalette();
  const sel = useApp((s) => s.selection);
  const hover = useHover((s) => s.id);
  const d = derive(program);
  const selPos = useMemo(
    () => (sel.line != null ? segmentsForMoves(program.moves, d.byLine.get(sel.line) ?? []) : null),
    [program, d, sel.line],
  );
  const hovPos = useMemo(() => (hover != null ? segmentsForMoves(program.moves, [hover]) : null), [program, hover]);
  return (
    <>
      {selPos && selPos.length > 0 && <FatSegments positions={selPos} color={pal.select} width={5} depthTest={false} renderOrder={10} />}
      {hovPos && hovPos.length > 0 && (
        <FatSegments positions={hovPos} color={pal.fg} width={4.5} opacity={0.75} depthTest={false} renderOrder={11} />
      )}
    </>
  );
}

function Label({ position, children, tone = "muted" }: { position: Vec3; children: React.ReactNode; tone?: "muted" | "warn" | "fg" }) {
  return (
    <Html position={position} center zIndexRange={[5, 0]} style={{ pointerEvents: "none" }}>
      <div
        className={
          "whitespace-nowrap rounded border border-line bg-panel/90 px-1.5 py-0.5 font-mono text-2xs " +
          (tone === "warn" ? "text-warn" : tone === "fg" ? "text-fg" : "text-muted")
        }
      >
        {children}
      </div>
    </Html>
  );
}

function WorkVolume({ vol, plate = true }: { vol: Bounds; plate?: boolean }) {
  const pal = usePalette();
  const size: Vec3 = [vol.max[0] - vol.min[0], vol.max[1] - vol.min[1], vol.max[2] - vol.min[2]];
  const center: Vec3 = [(vol.min[0] + vol.max[0]) / 2, (vol.min[1] + vol.max[1]) / 2, (vol.min[2] + vol.max[2]) / 2];
  const edges = useMemo(() => new THREE.EdgesGeometry(new THREE.BoxGeometry(...size)), [size[0], size[1], size[2]]);
  useEffect(() => () => edges.dispose(), [edges]);
  const plateT = 10;
  return (
    <group>
      {plate && (
        <mesh position={[center[0], center[1], vol.min[2] - plateT / 2 - 0.4]} renderOrder={-1}>
          <boxGeometry args={[size[0], size[1], plateT]} />
          <meshBasicMaterial color={pal.table} transparent opacity={pal.tableAlpha} depthWrite={false} />
        </mesh>
      )}
      <lineSegments geometry={edges} position={center}>
        <lineBasicMaterial color={pal.volume} transparent opacity={0.35} />
      </lineSegments>
      <Label position={[vol.max[0], vol.min[1], vol.max[2]]}>
        work volume {size[0].toFixed(0)}×{size[1].toFixed(0)}×{size[2].toFixed(0)} mm
      </Label>
    </group>
  );
}

function RobotBase({ at, status }: { at: Vec3; status: string | undefined }) {
  const pal = usePalette();
  const ring = useMemo(() => {
    const pts: THREE.Vector3[] = [];
    for (let i = 0; i <= 64; i++) {
      const t = (i / 64) * Math.PI * 2;
      pts.push(new THREE.Vector3(Math.cos(t) * 110, Math.sin(t) * 110, 0));
    }
    return new THREE.BufferGeometry().setFromPoints(pts);
  }, []);
  useEffect(() => () => ring.dispose(), [ring]);
  return (
    <group position={at}>
      <lineLoop geometry={ring}>
        <lineBasicMaterial color={pal.faint} />
      </lineLoop>
      <mesh rotation={[Math.PI / 2, 0, 0]} position={[0, 0, 40]}>
        <cylinderGeometry args={[60, 80, 80, 32, 1, true]} />
        <meshBasicMaterial color={pal.faint} wireframe transparent opacity={0.35} />
      </mesh>
      <Label position={[0, 0, 120]} tone={status === "verified" ? "fg" : "warn"}>
        robot base{status && status !== "verified" ? ` · ${status.toUpperCase()}` : ""}
      </Label>
    </group>
  );
}

function Axes({ size }: { size: number }) {
  const cols = useMemo(() => [new THREE.Color("#d9534f"), new THREE.Color("#4fae5a"), new THREE.Color("#5b8def")], []);
  const segs = useMemo(
    () => [0, 1, 2].map((k) => new Float32Array([0, 0, 0, k === 0 ? size : 0, k === 1 ? size : 0, k === 2 ? size : 0])),
    [size],
  );
  return (
    <group>
      {segs.map((p, k) => (
        <FatSegments key={k} positions={p} color={cols[k]} width={1.5} renderOrder={3} />
      ))}
      {(["X", "Y", "Z"] as const).map((a, i) => (
        <Html
          key={a}
          position={[i === 0 ? size * 1.15 : 0, i === 1 ? size * 1.15 : 0, i === 2 ? size * 1.15 : 0]}
          center
          style={{ pointerEvents: "none" }}
          zIndexRange={[5, 0]}
        >
          <span className="font-mono text-2xs font-bold" style={{ color: ["#d9534f", "#4fae5a", "#5b8def"][i] }}>
            {a}
          </span>
        </Html>
      ))}
    </group>
  );
}

function TorchIndicator({ program, size }: { program: ProgramView; size: number }) {
  const pal = usePalette();
  const sel = useApp((s) => s.selection);
  const axis = program.scene.torch_axis_in_work;
  const d = derive(program);
  const tip = useMemo<Vec3 | null>(() => {
    const ids = sel.moveId != null ? [sel.moveId] : sel.line != null ? d.byLine.get(sel.line) : undefined;
    const moves = program.moves;
    if (ids?.length) return moves.get(ids[ids.length - 1])?.end ?? null;
    for (let i = 0; i < moves.length; i++) if (moves.deposit[i] === 1 && moves.hasStart(i)) return moves.get(i)!.start;
    return null;
  }, [program, sel, d]);
  if (!axis || !tip) return null;
  const a = new THREE.Vector3(...axis).normalize();
  const q = new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 1, 0), a.clone().negate());
  const L = size * 1.6;
  const h = size * 0.42;
  const at = (k: number): Vec3 => [tip[0] - a.x * k, tip[1] - a.y * k, tip[2] - a.z * k];
  const neck = new Float32Array([...at(h + size * 0.08), ...at(L)]);
  return (
    <group>
      <FatSegments positions={neck} color={pal.select} width={2} opacity={0.85} depthTest={false} renderOrder={12} />
      <mesh position={at(h / 2 + size * 0.04)} quaternion={q} renderOrder={12}>
        <coneGeometry args={[h * 0.26, h, 24, 1]} />
        <meshBasicMaterial color={pal.select} transparent opacity={0.45} depthTest={false} />
      </mesh>
    </group>
  );
}

/** Screen-space hover + click picking over the visible segments. */
function Picker({ program }: { program: ProgramView }) {
  const { gl, camera, size } = useThree();
  const vp = useRef(new THREE.Matrix4());
  useEffect(() => {
    const el = gl.domElement;
    let raf = 0;
    let last: PointerEvent | null = null;
    let down: { x: number; y: number } | null = null;
    const run = () => {
      raf = 0;
      if (!last) return;
      const r = el.getBoundingClientRect();
      const x = last.clientX - r.left;
      const y = last.clientY - r.top;
      const pick = useHover.getState().pickSet;
      if (!pick || pick.count === 0) return useHover.getState().set(null, x, y);
      camera.updateMatrixWorld();
      vp.current.multiplyMatrices(camera.projectionMatrix, camera.matrixWorldInverse);
      const i = pickSegment(pick.positions, vp.current.elements, r.width, r.height, x, y, 7);
      useHover.getState().set(i >= 0 ? pick.moveIds[i] : null, x, y);
    };
    const onMove = (e: PointerEvent) => {
      if (e.buttons !== 0) {
        if (useHover.getState().id != null) useHover.getState().set(null, 0, 0);
        return;
      }
      last = e;
      if (!raf) raf = requestAnimationFrame(run);
    };
    const onLeave = () => {
      last = null;
      useHover.getState().set(null, 0, 0);
    };
    const onDown = (e: PointerEvent) => {
      down = { x: e.clientX, y: e.clientY };
    };
    const onUp = (e: PointerEvent) => {
      if (!down || e.button !== 0) return;
      const moved = Math.hypot(e.clientX - down.x, e.clientY - down.y);
      down = null;
      if (moved > 4) return;
      last = e;
      run();
      const id = useHover.getState().id;
      if (id != null) {
        select(program.moves.line[id], "viewport", id);
        if (useApp.getState().view.showRobot && program.robot?.samples.length) {
          const i = nearestSampleForMove(derive(program).robot.firstSampleOfMove, id);
          if (i >= 0) {
            setPlaying(false);
            setPlaybackIndex(i);
          }
        }
        // show the source line; the KRL tab follows the selection by itself
        const tab = useApp.getState().tab;
        if (tab !== "gcode" && tab !== "krl") setTab("gcode");
      } else select(null, "viewport");
    };
    el.addEventListener("pointermove", onMove);
    el.addEventListener("pointerleave", onLeave);
    el.addEventListener("pointerdown", onDown);
    el.addEventListener("pointerup", onUp);
    return () => {
      cancelAnimationFrame(raf);
      el.removeEventListener("pointermove", onMove);
      el.removeEventListener("pointerleave", onLeave);
      el.removeEventListener("pointerdown", onDown);
      el.removeEventListener("pointerup", onUp);
    };
  }, [gl, camera, program, size]);
  return null;
}

const PRESET_DIRS: Record<"iso" | "top" | "front" | "cell", Vec3> = {
  iso: [-0.85, -1.25, 0.95],
  cell: [-0.6, -1.25, 1.05],
  top: [0, -0.0008, 1],
  front: [0, -1, 0.0008],
};

function CameraRig({
  partBox,
  isoBox,
  cellBox,
  reserveRight = 0,
  reserveLeft = 0,
}: {
  partBox: Bounds;
  isoBox: Bounds;
  cellBox: Bounds;
  reserveRight?: number;
  reserveLeft?: number;
}) {
  const ref = useRef<ElementRef<typeof CameraControls>>(null);
  const cam = useApp((s) => s.camera);
  const { camera, size } = useThree();
  const first = useRef(true);
  useEffect(() => {
    const c = ref.current;
    if (!c) return;
    const aspect = size.width / Math.max(1, size.height);
    let dir: Vec3;
    if (cam.preset === "fit") {
      const p = camera.position, t = c.getTarget(new THREE.Vector3());
      dir = [p.x - t.x, p.y - t.y, p.z - t.z];
    } else dir = PRESET_DIRS[cam.preset];
    const box = cam.preset === "cell" ? cellBox : cam.preset === "iso" ? isoBox : partBox;
    const pad = cam.preset === "iso" ? 1.35 : cam.preset === "cell" ? 1.05 : 1.2;
    const animate = !first.current;
    first.current = false;
    if (camera instanceof THREE.OrthographicCamera) {
      // Orthographic: park the camera far out along dir and frame with zoom.
      const v = fitView(box, dir, [0, 0, 1], 35, aspect, pad);
      const n = Math.hypot(...dir) || 1;
      const far = 20000;
      // Leave room on the right (Blueprint's title block) / left (start screen) and shift the view centre to match.
      const w = Math.max(200, size.width - reserveRight - reserveLeft);
      const zoom = Math.min(w / (2 * v.halfWidth * pad), size.height / (2 * v.halfHeight * pad));
      void c.setLookAt(v.center[0] + (dir[0] / n) * far, v.center[1] + (dir[1] / n) * far, v.center[2] + (dir[2] / n) * far, ...v.center, animate);
      void c.zoomTo(zoom, animate);
      void c.setFocalOffset((reserveRight - reserveLeft) / 2 / zoom, 0, 0, animate);
    } else {
      const fov = (camera as THREE.PerspectiveCamera).fov;
      const w = Math.max(200, size.width - reserveRight - reserveLeft);
      const v = fitView(box, dir, [0, 0, 1], fov, w / Math.max(1, size.height), pad);
      void c.setLookAt(...v.position, ...v.center, animate);
      // world units per pixel at the target distance, to shift the view centre
      const perPx = (2 * v.distance * Math.tan(((fov / 2) * Math.PI) / 180)) / Math.max(1, size.height);
      void c.setFocalOffset(((reserveRight - reserveLeft) / 2) * perPx, 0, 0, animate);
    }
  }, [cam.seq]);
  return (
    <CameraControls
      ref={ref}
      makeDefault
      dollyToCursor
      minDistance={5}
      maxDistance={30000}
      minZoom={0.02}
      maxZoom={400}
      smoothTime={0.18}
      draggingSmoothTime={0.06}
    />
  );
}

/** Width of the title block docked over the view; framing keeps the part clear of it. */
const TITLE_BLOCK_W = 380;

/** Short ticks on the path where the robot check found an issue (red = error, orange = warning). */
function IssueTicks({ program, size }: { program: ProgramView; size: number }) {
  const pal = usePalette();
  const d = derive(program);
  const geo = useMemo(() => {
    const err: number[] = [];
    const warn: number[] = [];
    d.robot.issueSamples.forEach((idx, k) => {
      const tcp = idx >= 0 && idx < program.robot!.samples.length ? program.robot!.samples.tcp(idx) : undefined;
      if (!tcp) return;
      (d.robot.issueSeverity[k] === "error" ? err : warn).push(tcp[0], tcp[1], tcp[2], tcp[0], tcp[1], tcp[2] + size);
    });
    return { err: new Float32Array(err), warn: new Float32Array(warn) };
  }, [program, d, size]);
  return (
    <>
      {geo.warn.length > 0 && <FatSegments positions={geo.warn} color={tokenColor("warn")} width={3} depthTest={false} renderOrder={13} />}
      {geo.err.length > 0 && <FatSegments positions={geo.err} color={pal.off} width={3.5} depthTest={false} renderOrder={14} />}
    </>
  );
}

/**
 * The 3D scene of a program, or (`reserveLeft` > 0, start screen) of the robot at HOME before
 * one loads: then there is no title block on the right, and the left is kept for the drop zone.
 */
export function Scene({ program, reserveLeft = 0 }: { program: ProgramView; reserveLeft?: number }) {
  const view = useApp((s) => s.view);
  const pal = usePalette();
  const baseStatus = useApp((s) => s.session?.config.sections.find((x) => x.name === "base")?.status);
  const filter = useMemo<PathFilter>(
    () => ({ layerMax: view.layerMax, layerOnly: view.layerOnly, showTravel: view.showTravel, showRapids: view.showRapids }),
    [view.layerMax, view.layerOnly, view.showTravel, view.showRapids],
  );
  const vol = program.scene.work_volume;
  const partBox = program.bounds ?? vol ?? { min: [-100, -100, 0], max: [100, 100, 50] };
  const rb = program.robot?.base_in_work;
  const robotBase: Vec3 | null = rb ? [rb.x, rb.y, rb.z] : program.scene.robot_base_in_work;
  const cellBox = unionBounds(partBox, vol, robotBase ? { min: robotBase, max: [robotBase[0], robotBase[1], robotBase[2] + 150] } : null) ?? partBox;
  const robotOn = robotDrawn(program, view.showRobot);
  const isoBox = (robotOn && unionBounds(partBox, boundsOfPoints(program.robot!.samples.get(0)!.points))) || partBox;
  const cellBoxes = program.robot?.cell ?? [];
  const ext = Math.max(partBox.max[0] - partBox.min[0], partBox.max[1] - partBox.min[1], partBox.max[2] - partBox.min[2]);
  const glyph = Math.min(50, Math.max(5, ext * 0.18));
  const gridExtent = vol ? Math.max(vol.max[0] - vol.min[0], vol.max[1] - vol.min[1]) : 600;
  // the grid is the table surface: the work volume footprint (so it never cuts through the robot)
  const gridSize: [number, number] = vol ? [vol.max[0] - vol.min[0], vol.max[1] - vol.min[1]] : [600, 600];
  const gridCenter = vol ? [(vol.min[0] + vol.max[0]) / 2, (vol.min[1] + vol.max[1]) / 2] : [0, 0];
  return (
    <>
      <CameraRig partBox={partBox} isoBox={isoBox} cellBox={cellBox} reserveRight={reserveLeft ? 0 : TITLE_BLOCK_W} reserveLeft={reserveLeft} />
      <hemisphereLight args={["#ffffff", "#40464f", 1.6]} position={[0, 0, 1]} />
      <directionalLight position={[-600, -900, 1400]} intensity={1.4} />
      {/* finite plane on the table: an infinite grid follows the camera (breaks with ortho) and would cut through the robot */}
      <Grid
        rotation={[Math.PI / 2, 0, 0]}
        position={[gridCenter[0], gridCenter[1], -0.05]}
        cellSize={10}
        sectionSize={100}
        cellThickness={0.6}
        sectionThickness={1}
        cellColor={pal.gridCell}
        sectionColor={pal.gridSection}
        fadeDistance={gridExtent * 4}
        fadeStrength={0.6}
        fadeFrom={0}
        args={gridSize}
        side={THREE.DoubleSide}
      />
      <Axes size={glyph * 1.4} />
      {vol && view.showVolume && <WorkVolume vol={vol} plate={cellBoxes.length === 0} />}
      {view.showVolume && cellBoxes.length > 0 && <CellBoxes boxes={cellBoxes} program={program} />}
      {view.showVolume && program.robot?.cell_mesh_url && <CellMesh program={program} url={program.robot.cell_mesh_url} />}
      {robotBase && view.showVolume && !robotOn && <RobotBase at={robotBase} status={baseStatus} />}
      <PathLines program={program} filter={filter} grow={robotOn} />
      {view.showToolAxis && <ToolAxisTicks program={program} filter={filter} size={Math.min(15, Math.max(4, glyph * 0.4))} />}
      {view.showEvents && <EventMarkers program={program} filter={filter} />}
      <Highlights program={program} />
      {robotOn ? (
        <>
          <RobotBody program={program} />
          <HitBead program={program} />
          <IssueTicks program={program} size={glyph * 0.9} />
          <PlaybackDriver program={program} />
        </>
      ) : (
        <TorchIndicator program={program} size={glyph} />
      )}
      <Picker program={program} />
    </>
  );
}
