import { describe, expect, it } from "vitest";
import type { RobotPreview } from "@/api/types";
import { SampleTable } from "@/api/tables";
import { buildRobotIndex } from "./robot";
import { hasPreview, previewProgram, robotDrawn } from "./preview";

// Shaped like SessionView.robot_preview for the mock cell (work frame mm).
const PREVIEW: RobotPreview = {
  status: "preview",
  reason: "no program loaded: the robot at HOME",
  model: {
    name: "KR 6 R1840-2 arc HW",
    status: "mock",
    source: "test",
    dims_mm: { d1: 425, a1: 170, a2: 810, a3: 210, d4: 837, d6: 80 },
    joint_limits_deg: [[-170, 170], [-185, 65], [-119, 181], [-165, 165], [-115, 140], [-350, 350]],
    max_speed_deg_s: null,
    catalog_id: "kr6_r1840_2_arc_hw_cell",
    mesh_base_url: "/robot-assets/kr6_r1840_2_arc_hw_cell/",
    torch_mesh_url: null,
  },
  base_in_work: { x: -1179.6, y: 406.4, z: -419.1, a: 0, b: 0, c: 0 },
  home_joints: [0, -90, 90, 0, 0, 0],
  samples: SampleTable.from([
    {
      move: 0,
      s: 0,
      joints: [0, -90, 90, 0, 0, 0],
      points: [[-1179.6, 406.4, -419.1], [-1009.6, 406.4, 5.9], [-1009.6, 406.4, 815.9], [-172.6, 406.4, 1025.9], [-92.6, 406.4, 1025.9], [214, 406.4, 918.9]],
      flange_x: [1, 0, 0],
      flange_z: [0, 0, 1],
      ok: true,
    },
  ]),
  issues: [],
  summary: { min_abs_a5_deg: null, joint_ranges_used_deg: null, branch: null, as_built: "not_checked" },
  cell: [{ name: "Pedestal", min: [-1486, 102, -889], max: [-876, 711, -419] }],
  cell_mesh_url: null,
  work_volume: { min: [-304.8, -457.2, 0], max: [304.8, 457.2, 400] },
};

describe("start screen: the robot at HOME", () => {
  it("needs one sample, a model and a base to draw", () => {
    expect(hasPreview(PREVIEW)).toBe(true);
    expect(hasPreview(null)).toBe(false);
    expect(hasPreview(undefined)).toBe(false);
    expect(hasPreview({ ...PREVIEW, samples: SampleTable.from([]) })).toBe(false);
    expect(hasPreview({ ...PREVIEW, model: null })).toBe(false);
    expect(hasPreview({ ...PREVIEW, status: "not_checked" })).toBe(false);
  });

  it("becomes an empty program whose robot is the preview, with the table outline", () => {
    const p = previewProgram(PREVIEW);
    expect(p.moves.length).toBe(0);
    expect(p.robot).toBe(PREVIEW);
    expect(p.scene.work_volume).toEqual(PREVIEW.work_volume);
    expect(p.scene.robot_base_in_work).toEqual([-1179.6, 406.4, -419.1]);
    expect(p.krl).toBeNull();
    // the viewer's robot index copes with a sample and no moves
    const idx = buildRobotIndex(p.moves, p.robot);
    expect(idx.times.length).toBe(1);
  });

  it("is drawn like a checked robot, and hidden with the Robot toggle off", () => {
    const p = previewProgram(PREVIEW);
    expect(robotDrawn(p, true)).toBe(true);
    expect(robotDrawn(p, false)).toBe(false);
    expect(robotDrawn({ robot: { ...PREVIEW, status: "not_checked" } }, true)).toBe(false);
    expect(robotDrawn({ robot: { ...PREVIEW, status: "checked" } }, true)).toBe(true);
  });
});
