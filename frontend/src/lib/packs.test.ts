import { describe, expect, it } from "vitest";
import type { CellDiff, TorchEntry } from "@/api/types";
import { boxDelta, cellDiffCounts, cellDiffRows, cellDiffSummary, describeTorchChange, tcpDiffers, torchNote, torchToolValues } from "./packs";

// Shaped like POST /api/packs/import's diff for the mock cell (ROBROOT mm).
const DIFF: CellDiff = {
  added: [{ name: "Fence", min: [-2000, -2000, -600], max: [2000, -1900, 2000] }],
  removed: [{ name: "Pallet / floor", min: [-409.5, -1219.2, -596.9], max: [1600.3, 406.4, -469.9] }],
  changed: [
    {
      name: "Weld table (top + legs)",
      from: { min: [874.8, -863.6, -473.1], max: [1484.4, 50.8, 419.1] },
      to: { min: [874.8, -863.6, -473.1], max: [1484.4, 50.8, 500] },
    },
  ],
  unchanged: [{ name: "Pedestal", min: [-306.3, -304.8, -469.9], max: [303.3, 304.8, 0] }],
};

describe("cell diff dialog", () => {
  it("lists changed boxes first, then added, removed, unchanged, with numbers in mm", () => {
    const rows = cellDiffRows(DIFF);
    expect(rows.map((r) => [r.kind, r.name])).toEqual([
      ["changed", "Weld table (top + legs)"],
      ["added", "Fence"],
      ["removed", "Pallet / floor"],
      ["unchanged", "Pedestal"],
    ]);
    expect(rows[0]).toMatchObject({
      from: "[874.8, -863.6, -473.1] → [1484.4, 50.8, 419.1]",
      to: "[874.8, -863.6, -473.1] → [1484.4, 50.8, 500.0]",
      delta: ["max z +80.9"],
    });
    expect(rows[1]).toMatchObject({ from: null, to: "[-2000.0, -2000.0, -600.0] → [2000.0, -1900.0, 2000.0]" });
    expect(rows[2]).toMatchObject({ to: null, from: "[-409.5, -1219.2, -596.9] → [1600.3, 406.4, -469.9]" });
  });

  it("names every moved coordinate with its sign, and ignores rounding noise", () => {
    expect(boxDelta({ min: [0, 0, 0], max: [1, 1, 1] }, { min: [-12, 0, 0.02], max: [1, 1.5, 1] })).toEqual(["min x −12.0", "max y +0.5"]);
    expect(boxDelta({ min: [0, 0, 0], max: [1, 1, 1] }, { min: [0, 0, 0], max: [1, 1, 1] })).toEqual([]);
  });

  it("summarises the counts and says when nothing would change", () => {
    expect(cellDiffCounts(DIFF)).toEqual({ changed: 1, added: 1, removed: 1, unchanged: 1 });
    expect(cellDiffSummary(DIFF)).toBe("1 changed · 1 added · 1 removed · 1 unchanged");
    expect(cellDiffSummary({ added: [], removed: [], changed: [], unchanged: DIFF.unchanged })).toBe("No change (1 box identical)");
  });
});

const TORCH: TorchEntry = {
  id: "my_torch",
  name: "My torch",
  status: "IMPORTED PACK - NOT A MEASURED TCP",
  source: "test",
  tcp_kuka: { x: 100, y: 0, z: 300, a: 0, b: -45, c: 0 },
  capsules_kuka: [{ name: "body", a: [0, 0, 0], b: [0, 0, 100], radius: 50 }],
  tcp_nominal: { x: 300, y: 0, z: -100, a: 0, b: 45, c: 0 },
  capsules: [{ name: "body", a: [0, 0, 0], b: [100, 0, 0], radius: 50 }],
  torch_axis: "+X",
  official: false,
  custom: true,
  mesh_url: "/torch-assets/my_torch/visual.glb?v=abc",
};

describe("torch picker: the [tool] values a choice writes", () => {
  const current = { torch_axis: "+X", frame: { x: 107, y: 0, z: 306.6, a: 0, b: -45, c: 0 }, torch_model: "old", torch_capsules: [] };

  it("writes KUKA $FLANGE values: the model and capsules, and the TCP only when asked", () => {
    const keep = torchToolValues(TORCH, current, false);
    expect(keep.torch_model).toBe("my_torch");
    expect(keep.flange_convention).toBe("kuka");
    expect(keep.torch_capsules).toEqual(TORCH.capsules_kuka);
    expect(keep.frame).toEqual(current.frame);
    expect(torchToolValues(TORCH, current, true).frame).toEqual(TORCH.tcp_kuka);
  });

  it("must set the TCP when [tool] has none or uses the other convention, and drops capsules a torch doesn't have", () => {
    const v = torchToolValues({ ...TORCH, capsules_kuka: [] }, { torch_capsules: [{ name: "x" }] }, false);
    expect(v.frame).toEqual(TORCH.tcp_kuka);
    expect(v.torch_axis).toBe("+X");
    expect("torch_capsules" in v).toBe(false);
    const xOut = torchToolValues(TORCH, { ...current, flange_convention: "x_out" }, false);
    expect(xOut.frame).toEqual(TORCH.tcp_kuka);
    expect(xOut.flange_convention).toBe("kuka");
  });

  it("compares TCPs and describes the change", () => {
    expect(tcpDiffers(current.frame, TORCH)).toBe(true);
    expect(tcpDiffers({ ...TORCH.tcp_kuka }, TORCH)).toBe(false);
    const rows = describeTorchChange(current, torchToolValues(TORCH, current, true));
    expect(rows.find((r) => r.label === "Torch")).toEqual({ label: "Torch", from: "old", to: "my_torch" });
    expect(rows.find((r) => r.label === "Collision capsules")?.to).toBe("body r50");
    expect(rows.find((r) => r.label === "TCP ($FLANGE)")?.to).toBe("100, 0, 300 mm · 0/-45/0°");
  });

  it("writes a one-line note that says the TCP is not measured", () => {
    expect(torchNote(TORCH, true)).toMatch(/imported pack\)\. TCP = the torch's NOMINAL TCP from CAD, NOT A MEASURED TCP/);
    expect(torchNote(TORCH, false)).toMatch(/TCP frame unchanged\.$/);
    expect(torchNote(TORCH, true)).not.toMatch(/[\n\r]/);
  });
});
