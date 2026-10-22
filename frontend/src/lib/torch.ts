import * as THREE from "three";
import type { RobotSample } from "@/api/types";

/** How the 3D view draws the torch: its CAD mesh at the flange, or the plain flange -> TCP line. */
export type TorchMode = "mesh" | "line";

/** Result of loading a torch mesh: which file, and whether it gave any triangles. */
export interface TorchLoad {
  url: string;
  ok: boolean;
}

/**
 * The mesh only when the back end names one ([tool] torch_model) and exactly that file has
 * loaded with triangles; otherwise (none configured, still loading, failed, stale) the line.
 */
export function torchMode(meshUrl: string | null | undefined, load: TorchLoad | null): TorchMode {
  return meshUrl && load?.ok && load.url === meshUrl ? "mesh" : "line";
}

/**
 * A sample's flange frame in the work frame (mm): origin = flange centre (points[4]), axes
 * flange X, Y = Z x X, flange Z. Torch meshes are authored in this frame.
 */
export function flangeMatrix(s: Pick<RobotSample, "points" | "flange_x" | "flange_z">, out = new THREE.Matrix4()): THREE.Matrix4 {
  const x = new THREE.Vector3(...s.flange_x).normalize();
  const z = new THREE.Vector3(...s.flange_z).normalize();
  const y = new THREE.Vector3().crossVectors(z, x).normalize();
  return out.makeBasis(x, y, z).setPosition(...s.points[4]);
}
