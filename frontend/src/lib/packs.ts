// Packs (docs/PACKS.md): the cell diff dialog's rows and the [tool] values a torch choice
// writes. No React, no DOM.
import type { CellDiff, Frame6, TorchEntry, Vec3 } from "@/api/types";
import type { ChangeRow } from "./robotLibrary";

export type DiffKind = "changed" | "added" | "removed" | "unchanged";

export interface DiffRow {
  kind: DiffKind;
  name: string;
  /** "[x, y, z] → [x, y, z]" in mm, or null (added: no "from"; removed: no "to") */
  from: string | null;
  to: string | null;
  /** changed boxes: the coordinates that moved, e.g. "max z +80.9" */
  delta: string[];
}

const AXES = ["x", "y", "z"] as const;
const mm = (v: number) => (Math.round(v * 10) / 10).toFixed(1).replace(/^-0\.0$/, "0.0");
const signed = (v: number) => (v > 0 ? "+" : v < 0 ? "−" : "±") + mm(Math.abs(v));

/** "[min] → [max]" of one box, mm with one decimal. */
export function boxText(min: Vec3, max: Vec3): string {
  return `[${min.map(mm).join(", ")}] → [${max.map(mm).join(", ")}]`;
}

/** The coordinates that differ between two boxes (> 0.05 mm), e.g. ["min x −12.0", "max z +80.9"]. */
export function boxDelta(from: { min: Vec3; max: Vec3 }, to: { min: Vec3; max: Vec3 }): string[] {
  const out: string[] = [];
  for (const which of ["min", "max"] as const)
    AXES.forEach((a, k) => {
      const d = to[which][k] - from[which][k];
      if (Math.abs(d) >= 0.05) out.push(`${which} ${a} ${signed(d)}`);
    });
  return out;
}

/** Rows for the diff dialog: changed first (what needs a look), then added, removed, unchanged. */
export function cellDiffRows(diff: CellDiff): DiffRow[] {
  return [
    ...diff.changed.map((c) => ({
      kind: "changed" as const,
      name: c.name,
      from: boxText(c.from.min, c.from.max),
      to: boxText(c.to.min, c.to.max),
      delta: boxDelta(c.from, c.to),
    })),
    ...diff.added.map((b) => ({ kind: "added" as const, name: b.name, from: null, to: boxText(b.min, b.max), delta: [] })),
    ...diff.removed.map((b) => ({ kind: "removed" as const, name: b.name, from: boxText(b.min, b.max), to: null, delta: [] })),
    ...diff.unchanged.map((b) => ({ kind: "unchanged" as const, name: b.name, from: boxText(b.min, b.max), to: null, delta: [] })),
  ];
}

export function cellDiffCounts(diff: CellDiff): Record<DiffKind, number> {
  return { changed: diff.changed.length, added: diff.added.length, removed: diff.removed.length, unchanged: diff.unchanged.length };
}

/** "2 changed · 1 added · 1 removed · 1 unchanged"; "No change" when applying changes nothing. */
export function cellDiffSummary(diff: CellDiff): string {
  const c = cellDiffCounts(diff);
  const parts = (["changed", "added", "removed", "unchanged"] as const).filter((k) => c[k]).map((k) => `${c[k]} ${k}`);
  return c.changed + c.added + c.removed === 0 ? `No change (${c.unchanged} box${c.unchanged === 1 ? "" : "es"} identical)` : parts.join(" · ");
}

// ---- torch choice

const FRAME_KEYS = ["x", "y", "z", "a", "b", "c"] as const;

function asFrame(v: unknown): Frame6 | null {
  const o = v as Record<string, unknown> | null;
  return o && FRAME_KEYS.every((k) => typeof o[k] === "number") ? (o as unknown as Frame6) : null;
}

/** Does the [tool] TCP differ from the torch's nominal TCP (KUKA $FLANGE values, more than 0.01 mm / 0.01°)? */
export function tcpDiffers(current: unknown, torch: Pick<TorchEntry, "tcp_kuka">): boolean {
  const f = asFrame(current);
  return !f || FRAME_KEYS.some((k) => Math.abs(f[k] - torch.tcp_kuka[k]) > 0.01);
}

/**
 * The torch's TCP must be written too when [tool] has none, or when its frame is in Soo's
 * internal flange convention ("x_out"): the capsules written are KUKA $FLANGE values, and one
 * section has one convention.
 */
export function tcpRequired(current: Record<string, unknown>): boolean {
  return !asFrame(current.frame) || typeof current.torch_axis !== "string" || current.flange_convention === "x_out";
}

/**
 * [tool] values for a torch choice, in KUKA's $FLANGE convention (as on the smartPAD):
 * torch_model and the torch's collision capsules always (none: the torch is checked as its
 * centre line); the TCP frame and torch axis only when `setTcp` (the user confirmed it) or
 * tcpRequired().
 */
export function torchToolValues(torch: TorchEntry, current: Record<string, unknown>, setTcp: boolean): Record<string, unknown> {
  const v: Record<string, unknown> = { ...current, torch_model: torch.id, flange_convention: "kuka" };
  if (torch.capsules_kuka.length)
    v.torch_capsules = torch.capsules_kuka.map((c) => ({ name: c.name, a: [...c.a], b: [...c.b], radius: c.radius }));
  else delete v.torch_capsules;
  if (setTcp || tcpRequired(current)) {
    v.frame = { ...torch.tcp_kuka };
    v.torch_axis = torch.torch_axis;
  }
  return v;
}

/** One-line [tool] note for a torch choice (notes end up in KRL comments). */
export function torchNote(torch: TorchEntry, setTcp: boolean): string {
  const tcp = setTcp
    ? "TCP = the torch's NOMINAL TCP from CAD, NOT A MEASURED TCP: measure it on the robot (XYZ 4-point + ABC 2-point)."
    : "TCP frame unchanged.";
  return `Torch chosen from the library: ${torch.name} (${torch.id}${torch.custom ? ", imported pack" : ""}). ${tcp}`.slice(0, 480);
}

const n1 = (v: number) => String(Math.round(v * 10) / 10);
const frameText = (v: unknown) => {
  const f = asFrame(v);
  return f ? `${n1(f.x)}, ${n1(f.y)}, ${n1(f.z)} mm · ${n1(f.a)}/${n1(f.b)}/${n1(f.c)}°` : "—";
};
const capsText = (v: unknown) =>
  Array.isArray(v) && v.length ? v.map((c) => `${String((c as { name?: unknown }).name)} r${n1(Number((c as { radius?: unknown }).radius))}`).join(", ") : "none (centre line)";

/** What a torch choice replaces, for the confirmation step. */
export function describeTorchChange(current: Record<string, unknown>, next: Record<string, unknown>): ChangeRow[] {
  return [
    { label: "Torch", from: String(current.torch_model ?? "—"), to: String(next.torch_model ?? "—") },
    { label: "Collision capsules", from: capsText(current.torch_capsules), to: capsText(next.torch_capsules) },
    { label: "TCP ($FLANGE)", from: frameText(current.frame), to: frameText(next.frame) },
    { label: "Torch axis", from: String(current.torch_axis ?? "—"), to: String(next.torch_axis ?? "—") },
  ];
}
