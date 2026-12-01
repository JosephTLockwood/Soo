import { useFrame, useThree } from "@react-three/fiber";
import { useEffect, useMemo, useRef } from "react";
import * as THREE from "three";
import type { CellBox, ProgramView, RobotSample, Vec3 } from "@/api/types";
import { sampleAtTime } from "@/lib/robot";
import { derive, select, useApp } from "@/store/app";
import { setPlaybackIndex, setPlaying, usePlayback } from "@/store/playback";
import { tokenColor } from "./three-utils";

const UP = new THREE.Vector3(0, 1, 0);
const tmpA = new THREE.Vector3();
const tmpB = new THREE.Vector3();

/** Place a unit-height Y-axis mesh (capsule/cylinder) between two points. */
function placeBetween(obj: THREE.Object3D, a: Vec3, b: Vec3) {
  tmpA.set(...a);
  tmpB.set(...b);
  obj.position.copy(tmpA).add(tmpB).multiplyScalar(0.5);
  const dir = tmpB.sub(tmpA);
  const L = dir.length();
  if (L > 1e-6) obj.quaternion.setFromUnitVectors(UP, dir.divideScalar(L));
}

export function useRobotColors() {
  const theme = useApp((s) => s.theme);
  return useMemo(() => {
    void theme;
    return { link: tokenColor("robot"), joint: tokenColor("robot-joint"), torch: tokenColor("torch"), bad: tokenColor("bad") };
  }, [theme]);
}

interface Link {
  from: number;
  to: number;
  radius: number;
}

// points: [base, A2 axis centre, A3 axis centre, wrist centre, flange centre, TCP]; 6 = column top
const LINKS: Link[] = [
  { from: 0, to: 6, radius: 95 },
  { from: 6, to: 1, radius: 70 },
  { from: 1, to: 2, radius: 58 },
  { from: 2, to: 3, radius: 46 },
  { from: 3, to: 4, radius: 34 },
];

function withColumnTop(s: RobotSample): Vec3[] {
  const [base, a2] = s.points;
  return [...s.points, [base[0], base[1], a2[2]]];
}

/**
 * Simple stand-in for the arm: capsules between the joint centres from `samples[i].points`,
 * discs on the A2/A3 axes, a ball at the wrist and the torch from flange to TCP.
 * Updated imperatively from the playback store, so playing never re-renders React.
 */
export function RobotArm({ program, torchLine = true }: { program: ProgramView; torchLine?: boolean }) {
  const robot = program.robot!;
  const colors = useRobotColors();
  const invalidate = useThree((s) => s.invalidate);
  const group = useRef<THREE.Group>(null);

  const parts = useMemo(() => {
    const first = withColumnTop(robot.samples.get(0)!);
    const link = new THREE.MeshStandardMaterial({ color: colors.link, roughness: 0.55, metalness: 0.25 });
    const joint = new THREE.MeshStandardMaterial({ color: colors.joint, roughness: 0.6, metalness: 0.2 });
    const torch = new THREE.MeshStandardMaterial({ color: colors.torch, roughness: 0.5, metalness: 0.3 });
    const links = LINKS.map((l) => {
      const L = Math.max(1, new THREE.Vector3(...first[l.from]).distanceTo(new THREE.Vector3(...first[l.to])));
      const g = new THREE.CapsuleGeometry(l.radius, Math.max(1, L - 2 * l.radius * 0.6), 6, 24);
      const mesh = new THREE.Mesh(g, link);
      mesh.userData.baseLen = L;
      return mesh;
    });
    const disc = (r: number, h: number) => new THREE.Mesh(new THREE.CylinderGeometry(r, r, h, 32), joint);
    const discs = [disc(84, 150), disc(66, 125)];
    const wrist = new THREE.Mesh(new THREE.SphereGeometry(48, 24, 16), joint);
    const flange = disc(40, 18);
    // slim stand-in for the torch body: tip end (top of the unit cylinder) narrower than the neck
    const torchMesh = new THREE.Mesh(new THREE.CylinderGeometry(5, 10, 1, 16), torch);
    const baseDisc = new THREE.Mesh(new THREE.CylinderGeometry(150, 165, 60, 40), joint);
    return { link, joint, torch, links, discs, wrist, flange, torchMesh, baseDisc };
  }, [robot, colors]);

  useEffect(
    () => () => {
      for (const m of [...parts.links, ...parts.discs, parts.wrist, parts.flange, parts.torchMesh, parts.baseDisc]) m.geometry.dispose();
      parts.link.dispose();
      parts.joint.dispose();
      parts.torch.dispose();
    },
    [parts],
  );

  useEffect(() => {
    const apply = (index: number) => {
      const s = robot.samples.get(Math.min(index, robot.samples.length - 1));
      if (!s) return;
      const p = withColumnTop(s);
      LINKS.forEach((l, i) => {
        const mesh = parts.links[i];
        placeBetween(mesh, p[l.from], p[l.to]);
        const L = new THREE.Vector3(...p[l.from]).distanceTo(new THREE.Vector3(...p[l.to]));
        mesh.scale.set(1, Math.max(0.05, L / (mesh.userData.baseLen as number)), 1);
      });
      // A2 / A3 axes are horizontal, across the arm plane
      const radial = new THREE.Vector3(p[1][0] - p[0][0], p[1][1] - p[0][1], 0).normalize();
      const axis = new THREE.Vector3(-radial.y, radial.x, 0);
      [1, 2].forEach((k, i) => {
        parts.discs[i].position.set(...p[k]);
        parts.discs[i].quaternion.setFromUnitVectors(UP, axis);
      });
      parts.wrist.position.set(...p[3]);
      parts.flange.position.set(...p[4]);
      parts.flange.quaternion.setFromUnitVectors(UP, new THREE.Vector3(...s.flange_x));
      const torchTop: Vec3 = p[4];
      parts.torchMesh.scale.set(1, Math.max(1, new THREE.Vector3(...torchTop).distanceTo(new THREE.Vector3(...p[5]))), 1);
      placeBetween(parts.torchMesh, torchTop, p[5]);
      parts.baseDisc.position.set(p[0][0], p[0][1], p[0][2] + 30);
      parts.baseDisc.quaternion.setFromUnitVectors(UP, new THREE.Vector3(0, 0, 1));
      parts.link.color.copy(s.ok ? colors.link : colors.bad);
      parts.joint.color.copy(s.ok ? colors.joint : colors.bad);
      invalidate();
    };
    apply(usePlayback.getState().index);
    return usePlayback.subscribe((st, prev) => {
      if (st.index !== prev.index) apply(st.index);
    });
  }, [robot, parts, colors, invalidate]);

  return (
    <group ref={group}>
      {parts.links.map((m, i) => (
        <primitive key={`l${i}`} object={m} />
      ))}
      {parts.discs.map((m, i) => (
        <primitive key={`d${i}`} object={m} />
      ))}
      <primitive object={parts.wrist} />
      <primitive object={parts.flange} />
      {torchLine && <primitive object={parts.torchMesh} />}
      <primitive object={parts.baseDisc} />
    </group>
  );
}

/** Quiet translucent volumes for the cell boxes (table, pedestal, ...). */
export function CellBoxes({ boxes, program }: { boxes: CellBox[]; program: ProgramView }) {
  const theme = useApp((s) => s.theme);
  const [color, bad] = useMemo(() => {
    void theme;
    return [tokenColor("vp-volume"), tokenColor("bad")];
  }, [theme]);
  const d = derive(program);
  const hitBox = usePlayback((st) => {
    if (!useApp.getState().view.showRobot) return null;
    return d.robot.collisionBoxByMove.get(program.robot?.samples.moveOf(st.index) ?? -1) ?? null;
  });
  const items = useMemo(
    () =>
      boxes.map((b) => {
        const size: Vec3 = [b.max[0] - b.min[0], b.max[1] - b.min[1], b.max[2] - b.min[2]];
        const center: Vec3 = [(b.min[0] + b.max[0]) / 2, (b.min[1] + b.max[1]) / 2, (b.min[2] + b.max[2]) / 2];
        const geo = new THREE.BoxGeometry(...size.map((v) => Math.max(1, Math.abs(v))) as Vec3);
        return { name: b.name, center, geo, edges: new THREE.EdgesGeometry(geo) };
      }),
    [boxes],
  );
  useEffect(() => () => items.forEach((i) => (i.geo.dispose(), i.edges.dispose())), [items]);
  return (
    <group>
      {items.map((i, k) => (
        <group key={k} position={i.center}>
          <mesh geometry={i.geo} renderOrder={-2}>
            <meshBasicMaterial color={i.name === hitBox ? bad : color} transparent opacity={i.name === hitBox ? 0.14 : 0.05} depthWrite={false} />
          </mesh>
          <lineSegments geometry={i.edges}>
            <lineBasicMaterial color={i.name === hitBox ? bad : color} transparent opacity={i.name === hitBox ? 0.9 : 0.3} />
          </lineSegments>
        </group>
      ))}
    </group>
  );
}

/**
 * Advances playback while playing (real path time × speed) and mirrors the current sample's
 * G-code line into the selection, a few times a second so the viewers can keep up.
 */
export function PlaybackDriver({ program }: { program: ProgramView }) {
  const invalidate = useThree((s) => s.invalidate);
  const d = derive(program);
  const clock = useRef<{ t: number; lastSelect: number; line: number | null }>({ t: 0, lastSelect: 0, line: null });

  useEffect(() => {
    return usePlayback.subscribe((st, prev) => {
      if (st.playing && !prev.playing) {
        clock.current.t = d.robot.times[st.index] ?? 0;
        invalidate();
      }
      if (st.index !== prev.index && !st.playing) syncSelection(st.index, true);
    });
  }, [program, invalidate]);

  const syncSelection = (index: number, force: boolean) => {
    const move = program.robot?.samples.moveOf(index) ?? -1;
    if (!program.robot || index < 0 || index >= program.robot.samples.length) return;
    const line = move >= 0 && move < program.moves.length ? program.moves.line[move] : null;
    const now = performance.now();
    if (line === clock.current.line) return;
    if (!force && now - clock.current.lastSelect < 150) return;
    clock.current.line = line;
    clock.current.lastSelect = now;
    select(line, "playback", move);
  };

  useFrame((_, dt) => {
    const st = usePlayback.getState();
    if (!st.playing) return;
    const times = d.robot.times;
    if (!times.length) return setPlaying(false);
    clock.current.t += Math.min(dt, 0.1) * st.speed;
    const i = sampleAtTime(times, clock.current.t);
    if (i !== st.index) setPlaybackIndex(i);
    syncSelection(i, false);
    if (i >= times.length - 1) setPlaying(false);
    else invalidate();
  });
  return null;
}
