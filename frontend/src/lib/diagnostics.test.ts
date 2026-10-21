import { describe, expect, it } from "vitest";
import type { Diagnostic } from "@/api/types";
import { groupDiagnostics } from "./diagnostics";

const d = (code: string, line: number | null, stage: Diagnostic["stage"] = "robot"): Diagnostic => ({ severity: "error", code, message: code, line, text: null, stage });

describe("groupDiagnostics", () => {
  it("collapses the same code on the same line, keeps order", () => {
    const g = groupDiagnostics([d("A", 10), d("A", 11), d("A", 11), d("B", 11), d("A", 11), d("C", null), d("C", null)]);
    expect(g.map((x) => [x.d.code, x.d.line, x.count])).toEqual([
      ["A", 10, 1],
      ["A", 11, 3],
      ["B", 11, 1],
      ["C", null, 1],
      ["C", null, 1],
    ]);
  });
});
