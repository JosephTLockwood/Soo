import { describe, expect, it } from "vitest";
import { phraseMatches } from "./VerifyDialog";
import { fromFieldDraft, SECTION_SCHEMAS, setPath, toFieldDraft } from "./schema";
import { editorFor } from "./editors";

describe("config field drafts", () => {
  it("round-trips frame values and keeps keys the UI does not know", () => {
    const g = SECTION_SCHEMAS.tool;
    const values = { torch_axis: "+X", frame: { x: 0, y: 0, z: 400, a: 0, b: 0, c: 0 }, extra: 7 };
    const draft = toFieldDraft(g, values);
    expect(draft["frame.z"]).toBe("400");
    const out = fromFieldDraft(g, { ...draft, "frame.z": "412.5" }, values);
    expect(out.errors).toEqual({});
    expect(out.values).toEqual({ torch_axis: "+X", frame: { x: 0, y: 0, z: 412.5, a: 0, b: 0, c: 0 }, extra: 7 });
  });

  it("reports unparseable numbers instead of sending them", () => {
    const g = SECTION_SCHEMAS.speeds;
    const out = fromFieldDraft(g, { weld_min_m_s: "0.0o2", weld_max_m_s: "0.02", travel_m_s: "", travel_max_m_s: "1,5" }, {});
    expect(out.errors).toEqual({ weld_min_m_s: "Not a number" });
    expect(out.values).toEqual({ weld_max_m_s: 0.02, travel_max_m_s: 1.5 });
  });

  it("only sends complete Vec3 arrays", () => {
    const g = SECTION_SCHEMAS.limits;
    const full = fromFieldDraft(
      g,
      { "work_volume_min.0": "0", "work_volume_min.1": "0", "work_volume_min.2": "0", "work_volume_max.0": "600", "work_volume_max.1": "", "work_volume_max.2": "400" },
      { work_volume_max: [1, 2, 3] },
    );
    expect(full.values).toEqual({ work_volume_min: [0, 0, 0] });
  });

  it("setPath creates arrays for numeric keys and deletes on undefined", () => {
    expect(setPath({}, "a.0", 5)).toEqual({ a: [5] });
    expect(setPath({ a: { b: 1, c: 2 } }, "a.b", undefined)).toEqual({ a: { c: 2 } });
  });
});

describe("verify confirmation phrase", () => {
  it("needs the exact sentence (case/space/period tolerant)", () => {
    expect(phraseMatches("Confirmed by measurement on the real cell")).toBe(true);
    expect(phraseMatches("  confirmed  by measurement on the real cell. ")).toBe(true);
    expect(phraseMatches("Confirmed by measurement")).toBe(false);
    expect(phraseMatches("yes")).toBe(false);
  });
});

describe("robot and cell editors", () => {
  it("assembles joint limit pairs and optional joint lists", () => {
    const g = SECTION_SCHEMAS.robot;
    const limits = [[-170, 170], [-190, 45], [-120, 156], [-185, 185], [-120, 120], [-350, 350]];
    const values = { name: "KR", dims: { d1: 1, a1: 2, a2: 3, a3: 4, d4: 5, d6: 6 }, joint_limits_deg: limits, wrist_singularity_deg: 2, wrist_warning_deg: 10 };
    const draft = toFieldDraft(g, values);
    expect(draft["joint_limits_deg.1.0"]).toBe("-190");
    const out = fromFieldDraft(g, draft, values);
    expect(out.errors).toEqual({});
    expect(out.values.joint_limits_deg).toEqual(limits);
    expect(out.values).not.toHaveProperty("max_speed_deg_s"); // all empty = left out
    const partial = fromFieldDraft(g, { ...draft, "max_speed_deg_s.0": "220" }, values);
    expect(Object.keys(partial.errors)).toContain("max_speed_deg_s.1");
  });

  it("falls back to a key/value editor for unknown sections", () => {
    const e = editorFor({ name: "something_new" });
    const d = e.toDraft({ a: 1, b: "text", c: [1, 2] });
    const out = e.fromDraft(d, {});
    expect(out.values).toEqual({ a: 1, b: "text", c: [1, 2] });
  });

  it("edits cell boxes", () => {
    const e = editorFor({ name: "cell" });
    const d = e.toDraft({ boxes: [{ name: "table", min: [0, 0, -40], max: [600, 900, 0] }] });
    expect(e.fromDraft(d, {}).values).toEqual({ boxes: [{ name: "table", min: [0, 0, -40], max: [600, 900, 0] }] });
    const bad = e.fromDraft([{ name: "", min: ["0", "x", "0"], max: ["1", "1", "1"] }], {});
    expect(Object.keys(bad.errors).sort()).toEqual(["0.min.1", "0.name"]);
  });
});
