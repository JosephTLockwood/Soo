import { useThree } from "@react-three/fiber";
import { useEffect, useMemo, useState } from "react";
import * as THREE from "three";
import type { ProgramView } from "@/api/types";
import { flangeMatrix, type TorchLoad } from "@/lib/torch";
import { usePlayback } from "@/store/playback";
import { type LinkPart, loadLinkParts } from "./meshParts";
import { useRobotColors } from "./Robot";

/** Loads the torch mesh named by the back end; null until a load for `url` has finished. */
export function useTorchParts(url: string | null): (TorchLoad & { parts: LinkPart[] | null }) | null {
  const [load, setLoad] = useState<(TorchLoad & { parts: LinkPart[] | null }) | null>(null);
  useEffect(() => {
    if (!url) return;
    let live = true;
    loadLinkParts(url).then(
      (links) => {
        const parts = links.get("torch") ?? null;
        if (live) setLoad({ url, ok: !!parts?.length, parts });
      },
      (e) => {
        console.warn(`torch mesh not loaded (${url}):`, e);
        if (live) setLoad({ url, ok: false, parts: null });
      },
    );
    return () => {
      live = false;
    };
  }, [url]);
  return load;
}

/**
 * The torch from the cell CAD (flange frame, mm) at each sample's flange. Replaces the
 * flange -> TCP line; it is drawn where the real torch sits on the flange, so with a [tool]
 * TCP that is not its wire tip the wire does not end on the path (the check warns about that).
 */
export function TorchMesh({ program, parts }: { program: ProgramView; parts: LinkPart[] }) {
  const robot = program.robot!;
  const colors = useRobotColors();
  const invalidate = useThree((s) => s.invalidate);

  const rig = useMemo(() => {
    const metal = new THREE.MeshStandardMaterial({ color: colors.torch, roughness: 0.45, metalness: 0.35, side: THREE.DoubleSide });
    const dark = new THREE.MeshStandardMaterial({ color: colors.joint, roughness: 0.6, metalness: 0.2, side: THREE.DoubleSide });
    const group = new THREE.Group();
    group.matrixAutoUpdate = false;
    for (const p of parts) {
      const m = new THREE.Mesh(p.geometry, p.cls === "dark" ? dark : metal);
      m.matrixAutoUpdate = false;
      m.matrix.copy(p.matrix);
      group.add(m);
    }
    return { group, metal, dark };
  }, [parts, colors]);

  useEffect(
    () => () => {
      rig.metal.dispose();
      rig.dark.dispose(); // geometry is the shared cache's
    },
    [rig],
  );

  useEffect(() => {
    const apply = (index: number) => {
      const s = robot.samples.get(Math.min(index, robot.samples.length - 1));
      if (!s) return;
      flangeMatrix(s, rig.group.matrix);
      rig.group.matrixWorldNeedsUpdate = true;
      invalidate();
    };
    apply(usePlayback.getState().index);
    return usePlayback.subscribe((st, prev) => {
      if (st.index !== prev.index) apply(st.index);
    });
  }, [robot, rig, invalidate]);

  return <primitive object={rig.group} />;
}
