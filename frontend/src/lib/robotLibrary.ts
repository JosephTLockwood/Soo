// Robot library: picker logic (search, grouping, the [robot] values a choice writes) and
// the URDF chain math the 3D view poses the link meshes with. No React, no DOM.
import * as THREE from "three";
import type { RobotEntry, RobotSummary, UrdfJoint } from "@/api/types";

/** The cell's own robot first, then robots imported as packs, then KUKA families A-Z. */
const CELL_FAMILY = "ARC3D cell";
export const CUSTOM_FAMILY = "Custom";

/** Every word of the query must match the name, id, family or reach ("arc 1440", "quantec"). */
export function searchRobots(list: readonly RobotSummary[], query: string): RobotSummary[] {
  const words = query.toLowerCase().split(/\s+/).filter(Boolean);
  if (!words.length) return [...list];
  return list.filter((r) => {
    const hay = [r.name, r.id, r.family, r.reach_mm != null ? `r${r.reach_mm} ${r.reach_mm}` : "", r.arc ? "arc welding" : "", r.custom ? "custom imported pack" : ""]
      .join(" ")
      .toLowerCase();
    return words.every((w) => hay.includes(w));
  });
}

export interface RobotGroup {
  family: string;
  robots: RobotSummary[];
}

export function groupByFamily(list: readonly RobotSummary[]): RobotGroup[] {
  const groups = new Map<string, RobotSummary[]>();
  // imported packs are one group whatever family they name: they are the user's, not KUKA's
  for (const r of list) {
    const g = r.custom ? CUSTOM_FAMILY : r.family;
    groups.set(g, [...(groups.get(g) ?? []), r]);
  }
  const rank = (f: string) => (f === CELL_FAMILY ? 0 : f === CUSTOM_FAMILY ? 1 : 2);
  return [...groups.entries()]
    .sort(([a], [b]) => rank(a) - rank(b) || a.localeCompare(b))
    .map(([family, robots]) => ({
      family,
      robots: [...robots].sort((a, b) => (a.reach_mm ?? 0) - (b.reach_mm ?? 0) || a.name.localeCompare(b.name)),
    }));
}

function withinLimits(joints: unknown, limits: [number, number][]): joints is number[] {
  return (
    Array.isArray(joints) &&
    joints.length === 6 &&
    joints.every((v, i) => typeof v === "number" && v >= limits[i][0] && v <= limits[i][1])
  );
}

/**
 * [robot] values for a library choice. Machine values (dims, limits, speeds, collision radii)
 * come from the entry only; check settings (wrist thresholds, collision margin) and a home
 * position that is still inside the new limits are kept. Radii the entry doesn't have are
 * dropped (another robot's would be wrong), except the torch's, which isn't the robot.
 */
export function robotSectionValues(entry: RobotEntry, current: Record<string, unknown>): Record<string, unknown> {
  const v: Record<string, unknown> = {
    name: entry.name,
    source: entry.source,
    catalog_id: entry.id,
    dims: { ...entry.dims_mm },
    joint_limits_deg: entry.joint_limits_deg.map(([lo, hi]) => [lo, hi]),
  };
  if (entry.max_speed_deg_s) v.max_speed_deg_s = [...entry.max_speed_deg_s];
  const home = entry.home_joints ?? current.home_joints;
  if (withinLimits(home, entry.joint_limits_deg)) v.home_joints = [...home];
  for (const k of ["wrist_singularity_deg", "wrist_warning_deg", "collision_margin_mm"])
    if (typeof current[k] === "number") v[k] = current[k];
  const radii: Record<string, number> = { ...entry.link_radius_mm };
  const torch = (current.link_radius_mm as Record<string, unknown> | undefined)?.torch;
  if (typeof torch === "number" && radii.torch == null) radii.torch = torch;
  if (Object.keys(radii).length) v.link_radius_mm = radii;
  return v;
}

/** Note written with a library choice: where the values came from, and what is still unconfirmed. */
export function robotSectionNote(entry: RobotEntry): string {
  if (entry.custom)
    return (
      `Chosen from an imported robot pack: ${entry.name} (${entry.id}). Values are the pack's, not verified: ` +
      "confirm dims, joint limits and speeds against the robot and the controller's software limits ($SOFTN_END/$SOFTP_END) before setting Verified."
    );
  return (
    `Chosen from the robot library: ${entry.name}. Joint limits and speeds are KUKA's nominal values: ` +
    "confirm them against the controller's software limits ($SOFTN_END/$SOFTP_END) before setting Verified."
  );
}

/** The note without its first sentence (the dialog shows the name already). */
export function robotNoteCaveat(entry: RobotEntry): string {
  return robotSectionNote(entry).replace(/^Chosen from (?:the robot library|an imported robot pack): .+?\.\s+(?=[A-Z])/, "");
}

export interface ChangeRow {
  label: string;
  from: string;
  to: string;
}

const num = (x: unknown) => (typeof x === "number" ? String(Math.round(x * 10) / 10) : "?");
/** [1, 2] → "1 / 2"; [[-170, 170], ...] → "-170…170 / ..." */
const list = (v: unknown) =>
  Array.isArray(v) ? v.map((x) => (Array.isArray(x) ? `${num(x[0])}…${num(x[1])}` : num(x))).join(" / ") : "—";

/** What a choice replaces, for the confirmation step. */
export function describeChange(current: Record<string, unknown>, next: Record<string, unknown>): ChangeRow[] {
  const dims = (o: Record<string, unknown>) => {
    const d = (o.dims ?? {}) as Record<string, unknown>;
    return ["d1", "a1", "a2", "a3", "d4", "d6"].map((k) => (typeof d[k] === "number" ? (d[k] as number).toFixed(0) : "?")).join(" / ");
  };
  return [
    { label: "Model", from: String(current.name ?? "—"), to: String(next.name ?? "—") },
    { label: "Dims d1/a1/a2/a3/d4/d6 (mm)", from: current.dims ? dims(current) : "—", to: dims(next) },
    { label: "Joint limits (°)", from: list(current.joint_limits_deg), to: list(next.joint_limits_deg) },
    { label: "Max joint speed (°/s)", from: list(current.max_speed_deg_s), to: next.max_speed_deg_s ? list(next.max_speed_deg_s) : "none (speed check off)" },
  ];
}

const sameNumbers = (a: unknown, b: unknown): boolean =>
  Array.isArray(a) && Array.isArray(b)
    ? a.length === b.length && a.every((x, i) => sameNumbers(x, b[i]))
    : typeof a === "number" && typeof b === "number" && Math.abs(a - b) < 1e-6;

/** Which library values were changed by hand after choosing the entry. */
export function editedFields(entry: Pick<RobotEntry, "dims_mm" | "joint_limits_deg" | "max_speed_deg_s">, values: Record<string, unknown>): string[] {
  const out: string[] = [];
  const dims = (values.dims ?? {}) as Record<string, unknown>;
  if (Object.entries(entry.dims_mm).some(([k, v]) => !sameNumbers(dims[k], v))) out.push("dims");
  if (!sameNumbers(values.joint_limits_deg, entry.joint_limits_deg)) out.push("joint limits");
  const speeds = values.max_speed_deg_s;
  if (entry.max_speed_deg_s ? !sameNumbers(speeds, entry.max_speed_deg_s) : speeds != null) out.push("joint speeds");
  return out;
}

/** Source line under the robot section: library entry (and what was edited since), or hand-entered values. */
export function sourceLine(values: Record<string, unknown>, entry: RobotSummary | undefined, edited: readonly string[] = []): string {
  const id = typeof values.catalog_id === "string" ? values.catalog_id : null;
  const since = edited.length ? `, then edited by hand (${edited.join(", ")})` : "";
  if (id && entry) return `${entry.official ? "Library" : entry.custom ? "Imported pack" : "Library (this cell)"}${since} · ${entry.source}`;
  if (id) return `Robot library entry "${id}"${since} · ${String(values.source ?? "")}`;
  return values.source ? `Entered: ${String(values.source)}` : "No source given";
}

// ---- URDF chain (posing the link meshes)

/** KUKA ABC (deg): R = Rz(A) Ry(B) Rx(C). */
export function abcQuaternion(a: number, b: number, c: number): THREE.Quaternion {
  const d = Math.PI / 180;
  return new THREE.Quaternion().setFromEuler(new THREE.Euler(c * d, b * d, a * d, "ZYX"));
}

/** URDF rpy: R = Rz(y) Ry(p) Rx(r). */
export function rpyQuaternion([r, p, y]: readonly number[]): THREE.Quaternion {
  return new THREE.Quaternion().setFromEuler(new THREE.Euler(r, p, y, "ZYX"));
}

/** URDF joint values (rad) for KUKA axis values (deg), through the catalog's joint map. */
export function urdfJointValues(entry: Pick<RobotEntry, "urdf">, kukaDeg: readonly number[]): number[] {
  const map = entry.urdf?.joint_map ?? [];
  return kukaDeg.map((v, i) => (((map[i]?.sign ?? 1) * v + (map[i]?.offset_deg ?? 0)) * Math.PI) / 180);
}

/** Movable joints of the chain, in order (A1..A6). */
export function movableJoints(joints: readonly UrdfJoint[]): UrdfJoint[] {
  return joints.filter((j) => j.axis != null);
}

/**
 * Pose of every link in ROBROOT (mm) for KUKA joint values: the same math the viewer's
 * Object3D chain does, used to check the meshes against the back end's flange.
 */
export function linkPoses(entry: Pick<RobotEntry, "urdf">, kukaDeg: readonly number[]): Map<string, THREE.Matrix4> {
  const u = entry.urdf;
  const out = new Map<string, THREE.Matrix4>();
  if (!u) return out;
  const q = urdfJointValues(entry, kukaDeg);
  const one = new THREE.Vector3(1, 1, 1);
  out.set(u.root, new THREE.Matrix4().compose(new THREE.Vector3(...u.root_in_base.xyz_mm), rpyQuaternion(u.root_in_base.rpy), one));
  let k = 0;
  for (const j of u.joints) {
    const parent = out.get(j.parent);
    if (!parent) continue;
    const m = parent.clone().multiply(new THREE.Matrix4().compose(new THREE.Vector3(...j.xyz_mm), rpyQuaternion(j.rpy), one));
    if (j.axis) m.multiply(new THREE.Matrix4().makeRotationAxis(new THREE.Vector3(...j.axis).normalize(), q[k++] ?? 0));
    out.set(j.child, m);
  }
  return out;
}
