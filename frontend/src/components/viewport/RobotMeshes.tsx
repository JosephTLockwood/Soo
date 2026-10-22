import { useThree } from "@react-three/fiber";
import { useEffect, useMemo, useState } from "react";
import * as THREE from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import { toCreasedNormals } from "three/examples/jsm/utils/BufferGeometryUtils.js";
import type { ProgramView, RobotEntry, RobotSample, Vec3 } from "@/api/types";
import { abcQuaternion, linkPoses, movableJoints, rpyQuaternion, urdfJointValues } from "@/lib/robotLibrary";
import { useRobotEntry } from "@/store/robotLibrary";
import { usePlayback } from "@/store/playback";
import { RobotArm, useRobotColors } from "./Robot";

/** The meshes must put the flange where the back end's kinematics does, within this (mm). */
const FLANGE_CHECK_MM = 1;
const CREASE = (35 * Math.PI) / 180;

interface LinkPart {
  cls: string; // "shell" | "dark" (material name in the .glb)
  geometry: THREE.BufferGeometry;
  matrix: THREE.Matrix4; // relative to the link frame
}

// Link geometry per .glb URL; static library data, kept for the session.
const meshCache = new Map<string, Promise<Map<string, LinkPart[]>>>();

function loadLinkParts(url: string): Promise<Map<string, LinkPart[]>> {
  let p = meshCache.get(url);
  if (!p) {
    p = new GLTFLoader().loadAsync(url).then((gltf) => {
      const out = new Map<string, LinkPart[]>();
      gltf.scene.updateMatrixWorld(true);
      for (const link of gltf.scene.children) {
        const inv = link.matrixWorld.clone().invert();
        const parts: LinkPart[] = [];
        link.traverse((o) => {
          const mesh = o as THREE.Mesh;
          if (!mesh.isMesh) return;
          const mat = mesh.material as THREE.Material;
          // the .glb has no normals (smaller); creased normals keep CAD edges sharp
          parts.push({ cls: mat.name, geometry: toCreasedNormals(mesh.geometry, CREASE), matrix: inv.clone().multiply(mesh.matrixWorld) });
          mesh.geometry.dispose();
        });
        out.set(link.name, parts);
      }
      return out;
    });
    p.catch(() => meshCache.delete(url));
    meshCache.set(url, p);
  }
  return p;
}

function baseMatrix(program: ProgramView): THREE.Matrix4 | null {
  const b = program.robot?.base_in_work;
  if (!b) return null;
  return new THREE.Matrix4().compose(new THREE.Vector3(b.x, b.y, b.z), abcQuaternion(b.a, b.b, b.c), new THREE.Vector3(1, 1, 1));
}

/** Largest distance (mm) between the mesh chain's flange and the samples' flange centres. */
export function flangeMismatch(entry: RobotEntry, base: THREE.Matrix4, samples: readonly RobotSample[]): number {
  const picks = [0, Math.floor(samples.length / 2), samples.length - 1].filter((i, k, a) => i >= 0 && a.indexOf(i) === k);
  let worst = 0;
  const p = new THREE.Vector3();
  for (const i of picks) {
    const f = linkPoses(entry, samples[i].joints).get("flange");
    if (!f) return Infinity;
    p.setFromMatrixPosition(base.clone().multiply(f));
    worst = Math.max(worst, p.distanceTo(new THREE.Vector3(...samples[i].points[4])));
  }
  return worst;
}

/**
 * The robot: KUKA's link meshes posed with each sample's joint angles when the library has
 * meshes for the configured model, else (or while loading, or if anything doesn't add up)
 * the capsule stand-in.
 */
export function RobotBody({ program }: { program: ProgramView }) {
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

  if (!usable || !entry || !parts) return <RobotArm program={program} />;
  return <MeshArm program={program} entry={entry} links={parts.links} />;
}

const UP = new THREE.Vector3(0, 1, 0);

function MeshArm({ program, entry, links }: { program: ProgramView; entry: RobotEntry; links: Map<string, LinkPart[]> }) {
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
      const s = robot.samples[Math.min(index, robot.samples.length - 1)];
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
      <primitive object={rig.torch} />
    </group>
  );
}
