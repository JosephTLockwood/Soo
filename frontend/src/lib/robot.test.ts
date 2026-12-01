import { describe, expect, it } from "vitest";
import type { Move, RobotSample, RobotView } from "@/api/types";
import { MoveTable, SampleTable } from "@/api/tables";
import { buildRobotIndex, collisionBead, limitFraction, nearestSampleForMove, nextIssue, robotStatusText, sampleAtTime } from "./robot";

const move = (id: number, start: [number, number, number] | null, end: [number, number, number], vel = 0.01): Move => ({
  id, line: 10 + id, kind: "linear", deposit: true, bead: 1, layer: 0, start, end, feed_mm_min: 600, vel_m_s: vel,
});

const sample = (m: number, s: number, ok = true): RobotSample => ({
  move: m, s, joints: [0, -90, 90, 0, 45, 0], points: [], flange_x: [0, 0, -1], flange_z: [1, 0, 0], ok,
});

function robot(samples: RobotSample[], issues: RobotView["issues"] = []): RobotView {
  return {
    status: "checked",
    reason: null,
    model: { name: "m", status: "mock", source: "", dims_mm: { d1: 0, a1: 0, a2: 0, a3: 0, d4: 0, d6: 0 }, joint_limits_deg: [], max_speed_deg_s: null },
    base_in_work: null,
    home_joints: null,
    samples: SampleTable.from(samples),
    issues,
    summary: { min_abs_a5_deg: null, joint_ranges_used_deg: null, branch: null, as_built: "checked" },
    cell: [],
  };
}

// three 100 mm moves at 10 mm/s → 10 s each
const moves = MoveTable.from([move(0, null, [0, 0, 0]), move(1, [0, 0, 0], [100, 0, 0]), move(2, [100, 0, 0], [200, 0, 0]), move(3, [200, 0, 0], [300, 0, 0])]);

describe("robot playback index", () => {
  const r = robot(
    [sample(0, 1), sample(1, 0.5), sample(1, 1), sample(3, 0.5, false), sample(3, 1)],
    [
      { kind: "unreachable", severity: "error", move: 3, line: 13, message: "x" },
      { kind: "singularity", severity: "warning", move: 2, line: 12, message: "y" },
    ],
  );
  const idx = buildRobotIndex(moves, r);

  it("times samples along the path from $VEL.CP", () => {
    expect(Array.from(idx.times)).toEqual([0, 5, 10, 25, 30]);
    expect(sampleAtTime(idx.times, 12)).toBe(2);
    expect(sampleAtTime(idx.times, 999)).toBe(4);
    expect(sampleAtTime(idx.times, -1)).toBe(0);
  });

  it("maps moves to samples, skipping moves without one", () => {
    expect(Array.from(idx.firstSampleOfMove)).toEqual([0, 1, -1, 3]);
    expect(nearestSampleForMove(idx.firstSampleOfMove, 2)).toBe(3);
  });

  it("puts issues on their first bad sample and steps between them", () => {
    expect(idx.issueSamples).toEqual([3]);
    expect(idx.issueSeverity).toEqual(["error"]);
    expect(nextIssue(idx.issueSamples, 0, 1)).toBe(3);
    expect(nextIssue(idx.issueSamples, 3, 1)).toBeNull();
    expect(nextIssue(idx.issueSamples, 4, -1)).toBe(3);
  });
});

describe("robot helpers", () => {
  it("places joint values inside their limits", () => {
    expect(limitFraction(0, [-100, 100])).toBe(0.5);
    expect(limitFraction(500, [-100, 100])).toBe(1);
    expect(limitFraction(5, undefined)).toBe(0.5);
  });

  it("never calls the program safe", () => {
    expect(robotStatusText(robot([])).text).toBe("MOCK model · NOT VERIFIED · no issues");
    expect(robotStatusText({ ...robot([]), status: "not_checked", reason: "[robot] is unknown" }).text).toBe("Robot not checked: [robot] is unknown");
    expect(robotStatusText(undefined).tone).toBe("muted");
    for (const t of [robotStatusText(robot([])).text]) expect(t).not.toMatch(/safe|ready/i);
  });
});

describe("collision bead", () => {
  it("uses the bead field when sent, else the message", () => {
    expect(collisionBead({ kind: "collision", severity: "error", move: 1, line: 2, message: "x", bead: 4 })).toBe(4);
    expect(collisionBead({ kind: "collision", severity: "error", move: 1, line: 2, message: "Torch would hit bead 7 (layer 3)" })).toBe(7);
    expect(collisionBead({ kind: "unreachable", severity: "error", move: 1, line: 2, message: "bead 7" })).toBeNull();
  });
});

describe("real back-end collision messages", () => {
  const boxes = [{ name: "Weld table (top + legs)" }, { name: "Pedestal" }];
  it("finds the cell box", async () => {
    const { collisionBox } = await import("./robot");
    const i = { kind: "collision" as const, severity: "error" as const, move: 2, line: 10, message: "collision: forearm vs Weld table (top + legs) (within the 10 mm margin; 1 sample(s) on this move)" };
    expect(collisionBox(i, boxes)).toBe("Weld table (top + legs)");
    expect(collisionBead(i)).toBeNull();
  });
  it("finds the as-built bead", () => {
    const i = { kind: "collision" as const, severity: "error" as const, move: 9, line: 12, message: "travel TCP passes 0.0 mm from bead 1 (layer 0, deposited at G-code L6)" };
    expect(collisionBead(i)).toBe(1);
  });
});

describe("grouped robot issues", () => {
  it("covers move..last_move and keeps the line range", () => {
    const r = robot(
      [sample(1, 1), sample(2, 1, false), sample(3, 1, false)],
      [{ kind: "collision", severity: "error", move: 2, line: 12, last_move: 3, last_line: 13, message: "x", bead: 1 }],
    );
    const idx = buildRobotIndex(moves, r);
    expect(idx.issueSampleByLine.get(12)).toBe(1);
    expect(idx.issueLastLine.get(12)).toBe(13);
    expect(idx.collisionBeadByMove.get(2)).toBe(1);
    expect(idx.collisionBeadByMove.get(3)).toBe(1);
    expect(idx.collisionBeadByMove.has(1)).toBe(false);
  });
});

describe("regrip samples in playback", () => {
  it("take playback time, and the moves after them keep their own durations", () => {
    const grip = (part: "lift" | "ptp" | "lower"): RobotSample => ({ ...sample(1, 1), regrip: part });
    const samples = [sample(0, 1), sample(1, 1), grip("lift"), grip("ptp"), grip("ptp"), grip("lower"), sample(2, 1), sample(3, 1)];
    const t = buildRobotIndex(moves, robot(samples)).times;
    // strictly later sample by sample through the regrip: the arm does not jump
    for (let i = 2; i <= 5; i++) expect(t[i]).toBeGreaterThan(t[i - 1]);
    const added = t[5] - t[1];
    expect(added).toBeGreaterThan(0);
    // the 10 s moves after it are still 10 s apart, shifted by the regrip's playback time
    expect(t[6] - t[5]).toBeCloseTo(10, 6);
    expect(t[7] - t[6]).toBeCloseTo(10, 6);
    expect(t[7]).toBeCloseTo(30 + added, 6);
  });
});
