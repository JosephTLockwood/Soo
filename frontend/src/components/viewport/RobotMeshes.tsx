import { useThree } from "@react-three/fiber";
import { useEffect, useMemo, useState } from "react";
import * as THREE from "three";
import type { ProgramView, RobotEntry, Vec3 } from "@/api/types";
import type { SampleTable } from "@/api/tables";
import { abcQuaternion, linkPoses, movableJoints, rpyQuaternion, urdfJointValues } from "@/lib/robotLibrary";
import { torchMode } from "@/lib/torch";
import { useRobotEntry } from "@/store/robotLibrary";
import { usePlayback } from "@/store/playback";
import { useApp } from "@/store/app";
import { type LinkPart, loadLinkParts } from "./meshParts";
import { RobotArm, useRobotColors } from "./Robot";
import { tokenColor } from "./three-utils";
import { TorchMesh, useTorchParts } from "./Torch";

/** The meshes must put the flange where the back end's kinematics does, within this (mm). */
const FLANGE_CHECK_MM = 1;

function baseMatrix(program: ProgramView): THREE.Matrix4 | null {
  const b = program.robot?.base_in_work;
  if (!b) return null;
  return new THREE.Matrix4().compose(new THREE.Vector3(b.x, b.y, b.z), abcQuaternion(b.a, b.b, b.c), new THREE.Vector3(1, 1, 1));
}

/** Largest distance (mm) between the mesh chain's flange and the samples' flange centres. */
export function flangeMismatch(entry: RobotEntry, base: THREE.Matrix4, samples: Pick<SampleTable, "length" | "get">): number {
  const picks = [0, Math.floor(samples.length / 2), samples.length - 1].filter((i, k, a) => i >= 0 && a.indexOf(i) === k);
  let worst = 0;
  const p = new THREE.Vector3();
  for (const i of picks) {
    const s = samples.get(i)!;
    const f = linkPoses(entry, s.joints).get("flange");
    if (!f) return Infinity;
    p.setFromMatrixPosition(base.clone().multiply(f));
    worst = Math.max(worst, p.distanceTo(new THREE.Vector3(...s.points[4])));
  }
  return worst;
}

/**
 * The robot: KUKA's link meshes posed with each sample's joint angles when the library has
 * meshes for the configured model, else (or while loading, or if anything doesn't add up)
 * the capsule stand-in. The torch: its CAD mesh at the flange when [tool] names one and it
 * loaded, else the flange -> TCP line.
 */
export function RobotBody({ program }: { program: ProgramView }) {
  const torchUrl = program.robot?.model?.torch_mesh_url ?? null;
  const torch = useTorchParts(torchUrl);
  const meshTorch = torchMode(torchUrl, torch) === "mesh" && torch?.parts ? torch.parts : null;
  return (
    <>
      <ArmBody program={program} torchLine={!meshTorch} />
      {meshTorch && <TorchMesh program={program} parts={meshTorch} />}
    </>
  );
}

function ArmBody({ program, torchLine }: { program: ProgramView; torchLine: boolean }) {
  const model = program.robot?.model;
  const base = model?.mesh_base_url ?? null;
  const { entry } = useRobotEntry(base ? model?.catalog_id : null);
  const [parts, setParts] = useState<{ url: string; links: Map<string, LinkPart[]> } | null>(null);
  const url = base && entry?.meshes && entry.id === model?.catalog_id ? base + entry.meshes.file : null;

  useEffect(() => {
    if (!url) return;
    let live = true;
    loadLinkParts(url).then(
      (links) => live && setParts({ url, links }),
      (e) => console.warn(`robot meshes not loaded (${url}):`, e),
    );
    return () => {
      live = false;
    };
  }, [url]);

  const usable = useMemo(() => {
    const robot = program.robot;
    const bm = baseMatrix(program);
    if (!url || !entry?.urdf || parts?.url !== url || !bm || !robot?.samples.length) return false;
    const miss = flangeMismatch(entry, bm, robot.samples);
    if (miss > FLANGE_CHECK_MM) {
      console.warn(`robot meshes not used: their flange is ${miss.toFixed(2)} mm from the checked model's`);
      return false;
    }
    return true;
  }, [program, entry, parts, url]);

  if (!usable || !entry || !parts) return <RobotArm program={program} torchLine={torchLine} />;
  return <MeshArm program={program} entry={entry} links={parts.links} torchLine={torchLine} />;
}

const UP = new THREE.Vector3(0, 1, 0);

function MeshArm({ program, entry, links, torchLine }: { program: ProgramView; entry: RobotEntry; links: Map<string, LinkPart[]>; torchLine: boolean }) {
  const robot = program.robot!;
  const colors = useRobotColors();
  const invalidate = useThree((s) => s.invalidate);

  const rig = useMemo(() => {
    const u = entry.urdf!;
    const shell = new THREE.MeshStandardMaterial({ color: colors.link, roughness: 0.5, metalness: 0.15, side: THREE.DoubleSide });
    const dark = new THREE.MeshStandardMaterial({ color: colors.joint, roughness: 0.65, metalness: 0.2, side: THREE.DoubleSide });
    const torchMat = new THREE.MeshStandardMaterial({ color: colors.torch, roughness: 0.5, metalness: 0.3 });
    const root = new THREE.Group();
    root.matrixAutoUpdate = false;
    root.matrix.copy(baseMatrix(program)!);
    const frames = new Map<string, THREE.Object3D>();
    const rootLink = new THREE.Object3D();
    rootLink.position.set(...u.root_in_base.xyz_mm);
    rootLink.quaternion.copy(rpyQuaternion(u.root_in_base.rpy));
    root.add(rootLink);
    frames.set(u.root, rootLink);
    const motion: { obj: THREE.Object3D; axis: THREE.Vector3 }[] = [];
    for (const j of u.joints) {
      const parent = frames.get(j.parent);
      if (!parent) continue;
      const origin = new THREE.Object3D();
      origin.position.set(...j.xyz_mm);
      origin.quaternion.copy(rpyQuaternion(j.rpy));
      parent.add(origin);
      let link = origin;
      if (j.axis) {
        link = new THREE.Object3D();
        origin.add(link);
        motion.push({ obj: link, axis: new THREE.Vector3(...j.axis).normalize() });
      }
      frames.set(j.child, link);
    }
    const meshes: THREE.Mesh[] = [];
    for (const [name, list] of links) {
      const frame = frames.get(name);
      if (!frame) continue;
      for (const p of list) {
        const m = new THREE.Mesh(p.geometry, p.cls === "dark" ? dark : shell);
        m.matrixAutoUpdate = false;
        m.matrix.copy(p.matrix);
        frame.add(m);
        meshes.push(m);
      }
    }
    // torch stand-in from the flange to the TCP, as in the capsule robot
    const torch = new THREE.Mesh(new THREE.CylinderGeometry(5, 10, 1, 16), torchMat);
    return { root, motion, shell, dark, torchMat, torch, meshes };
  }, [entry, links, program, colors]);

  useEffect(
    () => () => {
      rig.shell.dispose();
      rig.dark.dispose();
      rig.torchMat.dispose();
      rig.torch.geometry.dispose();
    },
    [rig],
  );

  useEffect(() => {
    const n = movableJoints(entry.urdf!.joints).length;
    const a = new THREE.Vector3();
    const b = new THREE.Vector3();
    const apply = (index: number) => {
      const s = robot.samples.get(Math.min(index, robot.samples.length - 1));
      if (!s) return;
      const q = urdfJointValues(entry, s.joints);
      for (let k = 0; k < Math.min(n, rig.motion.length); k++) rig.motion[k].obj.quaternion.setFromAxisAngle(rig.motion[k].axis, q[k]);
      const [flange, tcp] = [s.points[4], s.points[5]] as [Vec3, Vec3];
      a.set(...flange);
      b.set(...tcp);
      const len = Math.max(1, a.distanceTo(b));
      rig.torch.scale.set(1, len, 1);
      rig.torch.position.copy(a).add(b).multiplyScalar(0.5);
      rig.torch.quaternion.setFromUnitVectors(UP, b.clone().sub(a).divideScalar(len));
      rig.shell.color.copy(s.ok ? colors.link : colors.bad);
      invalidate();
    };
    apply(usePlayback.getState().index);
    return usePlayback.subscribe((st, prev) => {
      if (st.index !== prev.index) apply(st.index);
    });
  }, [robot, entry, rig, colors, invalidate]);

  return (
    <group>
      <primitive object={rig.root} />
      {torchLine && <primitive object={rig.torch} />}
    </group>
  );
}

/**
 * The imported cell pack's display mesh (guarding, table, ...; ROBROOT mm) placed with the
 * robot base: quiet and translucent, display only (the check uses the [cell] boxes).
 */
export function CellMesh({ program, url }: { program: ProgramView; url: string }) {
  const theme = useApp((s) => s.theme);
  const invalidate = useThree((s) => s.invalidate);
  const [parts, setParts] = useState<{ url: string; list: LinkPart[] } | null>(null);
  useEffect(() => {
    let live = true;
    loadLinkParts(url).then(
      (links) => live && setParts({ url, list: [...links.values()].flat() }),
      (e) => console.warn(`cell mesh not loaded (${url}):`, e),
    );
    return () => {
      live = false;
    };
  }, [url]);
  const rig = useMemo(() => {
    const base = baseMatrix(program);
    if (!base || parts?.url !== url) return null;
    void theme;
    const mat = new THREE.MeshStandardMaterial({
      color: tokenColor("vp-volume"),
      roughness: 0.9,
      metalness: 0,
      transparent: true,
      opacity: 0.16,
      depthWrite: false,
      side: THREE.DoubleSide,
    });
    const group = new THREE.Group();
    group.matrixAutoUpdate = false;
    group.matrix.copy(base);
    for (const p of parts.list) {
      const m = new THREE.Mesh(p.geometry, mat);
      m.matrixAutoUpdate = false;
      m.matrix.copy(p.matrix);
      m.renderOrder = -3;
      group.add(m);
    }
    return { group, mat };
  }, [program, parts, url, theme]);
  useEffect(() => {
    invalidate();
    return () => rig?.mat.dispose(); // geometry is the shared cache's
  }, [rig, invalidate]);
  return rig ? <primitive object={rig.group} /> : null;
}
