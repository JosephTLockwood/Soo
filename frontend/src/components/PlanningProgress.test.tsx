// @vitest-environment jsdom
import { act } from "react";
import { createRoot } from "react-dom/client";
import { describe, expect, it } from "vitest";
import type { ProgramView } from "@/api/types";
import { useApp } from "@/store/app";
import { PlanningBanner } from "./PlanningProgress";
import { ProblemsPanel } from "./panels/ProblemsPanel";

// Rendered into the DOM (not to a string): server rendering reads the store's initial state.
(globalThis as { IS_REACT_ACT_ENVIRONMENT?: boolean }).IS_REACT_ACT_ENVIRONMENT = true;

function renderToStaticMarkup(node: React.ReactNode): string {
  const el = document.createElement("div");
  const root = createRoot(el);
  act(() => root.render(node));
  const html = el.innerHTML;
  act(() => root.unmount());
  return html;
}

const program = (analysis: "pending" | "done", ok: boolean) =>
  ({
    name: "vase.gcode",
    sha256: "x",
    analysis,
    ok,
    stage_failed: null,
    diagnostics: [],
    robot: { status: "not_checked", reason: "the robot planning has not run yet" },
  }) as unknown as ProgramView;

describe("a program whose robot planning is still running", () => {
  it("is shown as loading, not as blocked by errors", () => {
    useApp.setState({ busy: "Planning the robot…", progress: null });
    const html = renderToStaticMarkup(<ProblemsPanel program={program("pending", false)} />);
    expect(html).toContain("Planning the robot");
    expect(html).not.toContain("Export is blocked");
  });

  it("a finished program with errors still says export is blocked", () => {
    const html = renderToStaticMarkup(<ProblemsPanel program={program("done", false)} />);
    expect(html).toContain("Export is blocked");
  });

  it("the banner shows the round of at most how many, the step, how far and how long", () => {
    useApp.setState({
      busy: "Planning the robot…",
      progress: { active: true, phase: "poses", label: "Choosing torch poses", done: 30, total: 120, fraction: 0.25, round: 3, rounds: 16, elapsed_s: 75 },
    });
    const html = renderToStaticMarkup(<PlanningBanner />);
    expect(html).toContain("Round 3 of at most 16");
    expect(html).toContain("Choosing torch poses");
    expect(html).toContain("25%");
    expect(html).toContain("1:15");
    expect(html).toContain("width: 25%");
    const ticks = html.split('data-testid="round-ticks"')[1].split("</div>")[0];
    expect(ticks.match(/<span/g)).toHaveLength(16);
    expect(ticks.match(/animate-pulse/g)).toHaveLength(1);
  });

  it("before the first round (preparing): no round row", () => {
    useApp.setState({
      busy: "Planning the robot…",
      progress: { active: true, phase: "poses", label: "Preparing torch poses", done: 1, total: 4, fraction: 0.25, round: null, rounds: null, elapsed_s: 3 },
    });
    expect(renderToStaticMarkup(<PlanningBanner />)).not.toContain("Round");
  });
});
