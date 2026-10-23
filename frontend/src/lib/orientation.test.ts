import { describe, expect, it } from "vitest";
import type { OrientationCandidate } from "@/api/types";
import { suggestionRows, unsupportedText } from "./orientation";

const c = (up: OrientationCandidate["up"], rotate_deg: number, area: number, extra: Partial<OrientationCandidate> = {}) =>
  ({ up, rotate_deg, rank: 0, unsupported_mm2: area, worst_layer_mm2: area, overhang_layers: area ? 2 : 0, height_mm: 10, ...extra }) as OrientationCandidate;

describe("suggestionRows", () => {
  it("keeps the best turn per up axis and appends the current orientation", () => {
    const ranked = [c("-Z", 90, 0), c("-Z", 0, 0), c("+Y", 0, 50), c("+X", 0, 80), c("-X", 0, 90), c("+Z", 45, 400, { current: true })];
    const rows = suggestionRows(ranked);
    expect(rows.map((r) => `${r.up}@${r.rotate_deg}`)).toEqual(["-Z@90", "+Y@0", "+X@0", "+Z@45"]);
  });
  it("does not repeat the current one when it is already shown, and skips errors", () => {
    const ranked = [c("+Z", 0, 0, { current: true }), c("-Y", 0, 0, { error: "too many layers" }), c("-Z", 0, 10)];
    expect(suggestionRows(ranked).map((r) => r.up)).toEqual(["+Z", "-Z"]);
  });
});

describe("unsupportedText", () => {
  it("says plainly when nothing overhangs", () => {
    expect(unsupportedText(c("+Z", 0, 0))).toBe("no unsupported area");
    expect(unsupportedText(c("+Z", 0, 2323.7))).toBe("2,324 mm² unsupported in 2 layers");
  });
});
