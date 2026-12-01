import { describe, expect, it } from "vitest";
import type { TraceEntry } from "@/api/types";
import { TraceTable } from "@/api/tables";
import { tokenizeKrl } from "./krlHighlight";
import { defaultModuleName, KRL_NAME_RE, validateKrlName } from "./krlName";
import { buildTraceIndex, gcodeLineForKrl, krlLinesForGcode, moduleForGcode } from "./trace";

describe("KRL module names", () => {
  it.each(["A3D_SQUARE", "_x", "a", "ABCDEFGHIJKLMNOPQRSTUVWX"])("accepts %s", (n) => {
    expect(validateKrlName(n)).toBeNull();
    expect(KRL_NAME_RE.test(n)).toBe(true);
  });
  it.each([
    ["", /Enter/],
    ["1abc", /start/],
    ["A3D-SQUARE", /"-"/],
    ["A B", /" "/],
    ["ABCDEFGHIJKLMNOPQRSTUVWXY", /Too long/],
    ["ÄBC", /start/],
  ])("rejects %s", (n, why) => {
    expect(validateKrlName(n)).toMatch(why);
  });
  it("derives A3D_<STEM> from the file name", () => {
    expect(defaultModuleName("square.gcode")).toBe("A3D_SQUARE");
    expect(defaultModuleName("C:\\parts\\wall rounded-rect v2.nc")).toBe("A3D_WALL_ROUNDED_RECT_V2");
    expect(defaultModuleName("123.txt")).toBe("A3D_123");
    expect(defaultModuleName("")).toBe("A3D_PROGRAM");
    expect(defaultModuleName(null)).toBe("A3D_PROGRAM");
    const long = defaultModuleName("a_really_long_toolpath_name_for_bracket.gcode");
    expect(long.length).toBeLessThanOrEqual(24);
    expect(validateKrlName(long)).toBeNull();
    expect(validateKrlName(defaultModuleName("___.gcode"))).toBeNull();
  });
});

describe("trace lookup", () => {
  const trace: TraceEntry[] = [
    { module: "A3D_X", krl_line: 35, gcode_line: 3, what: "LIN" },
    { module: "A3D_X", krl_line: 39, gcode_line: 5, what: "trigger_on" },
    { module: "A3D_X", krl_line: 40, gcode_line: 6, what: "LIN" },
    { module: "A3D_X_P02", krl_line: 7, gcode_line: 12, what: "LIN" },
    { module: "A3D_X_P02", krl_line: 5, gcode_line: 12, what: "LIN" },
  ];
  const idx = buildTraceIndex(TraceTable.from(trace));

  it("maps a KRL line to its G-code line", () => {
    expect(gcodeLineForKrl(idx, "A3D_X", 40)).toBe(6);
    expect(gcodeLineForKrl(idx, "A3D_X", 39)).toBe(5);
    expect(gcodeLineForKrl(idx, "A3D_X", 41)).toBeNull();
    expect(gcodeLineForKrl(idx, "OTHER", 40)).toBeNull();
  });

  it("falls back to the trailing ;L<n> comment on motion lines only", () => {
    expect(gcodeLineForKrl(idx, "A3D_X", 99, "LIN {X 1,Y 2,Z 3} ; L17 G1 X1 | weld b1")).toBe(17);
    expect(gcodeLineForKrl(idx, "A3D_X", 99, "; L17 M100 -> bead 1")).toBeNull();
  });

  it("finds KRL lines (sorted) and the module for a G-code line", () => {
    expect(krlLinesForGcode(idx, 12, "A3D_X_P02")).toEqual([5, 7]);
    expect(krlLinesForGcode(idx, 12, "A3D_X")).toEqual([]);
    expect(moduleForGcode(idx, 12, ["A3D_X", "A3D_X_P02"])).toBe("A3D_X_P02");
    expect(moduleForGcode(idx, 999, ["A3D_X"])).toBeNull();
  });

  it("copes with a missing trace", () => {
    const empty = buildTraceIndex(null);
    expect(gcodeLineForKrl(empty, "A", 1)).toBeNull();
  });
});

describe("KRL highlighting", () => {
  it("tokenizes keywords, system vars, numbers and comments", () => {
    const t = tokenizeKrl("LIN {X 10.000,Y -5.5} ; L4 G1");
    expect(t[0]).toEqual({ t: "kw", s: "LIN" });
    expect(t.filter((x) => x.t === "num").map((x) => x.s)).toEqual(["10.000", "5.5"]);
    expect(t[t.length - 1]).toEqual({ t: "comment", s: "; L4 G1" });
    expect(tokenizeKrl("$VEL.CP=0.05")[0]).toEqual({ t: "sys", s: "$VEL.CP" });
    expect(tokenizeKrl("&ACCESS RVP")).toEqual([{ t: "directive", s: "&ACCESS RVP" }]);
    expect(tokenizeKrl("TRIGGER WHEN DISTANCE=0 DELAY=0 DO ARC3D_MOCK_ARC=TRUE").filter((x) => x.t === "kw").map((x) => x.s)).toEqual([
      "TRIGGER",
      "WHEN",
      "DISTANCE",
      "DELAY",
      "DO",
      "TRUE",
    ]);
  });
});
