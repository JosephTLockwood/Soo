// The robot at HOME before a program is loaded (SessionView.robot_preview): turned into a
// ProgramView with no motion, so the 3D view draws it with the same components as a program.
import type { ProgramView, RobotPreview } from "@/api/types";
import { MoveTable } from "@/api/tables";

/** A preview the start screen can draw: one sample, a robot model and a place in the work frame. */
export function hasPreview(p: RobotPreview | null | undefined): p is RobotPreview {
  return !!p && p.status === "preview" && p.samples.length > 0 && !!p.model && !!p.base_in_work;
}

/** An empty program whose robot is the preview (no moves, nothing to export). */
export function previewProgram(p: RobotPreview): ProgramView {
  const b = p.base_in_work;
  return {
    name: "",
    path: null,
    sha256: "robot-preview",
    text: "",
    line_count: 0,
    ok: true,
    stage_failed: null,
    diagnostics: [],
    moves: MoveTable.from([]),
    events: [],
    layers: [],
    stats: { moves: 0, beads: 0, layers: 0, weld_length_mm: 0, travel_length_mm: 0, est_time_s: null },
    bounds: null,
    scene: { work_volume: p.work_volume, robot_base_in_work: b ? [b.x, b.y, b.z] : null, torch_axis_in_work: null },
    krl: null,
    checks: {},
    production_blockers: [],
    robot: p,
  };
}

/** Is a program's robot (checked path or HOME preview) drawn as a robot? */
export function robotDrawn(program: Pick<ProgramView, "robot">, showRobot: boolean): boolean {
  const r = program.robot;
  return showRobot && (r?.status === "checked" || r?.status === "preview") && (r?.samples.length ?? 0) > 0;
}
