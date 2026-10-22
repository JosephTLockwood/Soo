import * as THREE from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import { toCreasedNormals } from "three/examples/jsm/utils/BufferGeometryUtils.js";

const CREASE = (35 * Math.PI) / 180;

/** One material class of one link of a library .glb (robot link or torch). */
export interface LinkPart {
  cls: string; // "shell" | "dark" (material name in the .glb)
  geometry: THREE.BufferGeometry;
  matrix: THREE.Matrix4; // relative to the link frame
}

// Link geometry per .glb URL; static library data, kept for the session (never disposed),
// except an imported pack's when it is replaced or removed (forgetMeshes).
const meshCache = new Map<string, Promise<Map<string, LinkPart[]>>>();

/** Drop cached meshes whose URL starts with `prefix` (a replaced robot pack keeps its URL). */
export function forgetMeshes(prefix: string) {
  for (const url of [...meshCache.keys()]) if (url.startsWith(prefix)) meshCache.delete(url);
}

/** Parts per top-level node ("base_link".."link_6", or "torch") of a library .glb. */
export function loadLinkParts(url: string): Promise<Map<string, LinkPart[]>> {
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
