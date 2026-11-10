import { ArrowUpRight, CheckCircle2, Loader2, OctagonX } from "lucide-react";
import type { Diagnostic, ProgramView, Severity, Stage } from "@/api/types";
import { cn } from "@/lib/cn";
import { groupDiagnostics } from "@/lib/diagnostics";
import { derive, select, setTab, useApp } from "@/store/app";
import { setPlaybackIndex, setPlaying } from "@/store/playback";
import { CountPill, SeverityIcon } from "@/components/ui/badges";
import { Tooltip } from "@/components/ui/tooltip";
import { PanelEmpty } from "./PanelEmpty";
import { isPlanning, PlanningNote } from "@/components/PlanningProgress";

const ORDER: Severity[] = ["error", "warning", "info"];
const TITLE: Record<Severity, string> = { error: "Errors", warning: "Warnings", info: "Info" };
const STAGES: Stage[] = ["config", "gcode", "plan", "robot"];
const STAGE_LABEL: Record<Stage, string> = { config: "Config", gcode: "G-code", plan: "Plan", robot: "Robot", slice: "Slicer" };

function StageTrack({ program }: { program: ProgramView }) {
  const failedAt = program.stage_failed ? STAGES.indexOf(program.stage_failed) : -1;
  return (
    <div className="flex items-center gap-1.5">
      {STAGES.map((s, i) => {
        let state = failedAt < 0 || i < failedAt ? "ok" : i === failedAt ? "fail" : "skip";
        const robotUnchecked = s === "robot" && program.robot?.status !== "checked";
        if (s === "robot" && isPlanning(program)) state = "busy";
        if (robotUnchecked && state === "ok") state = "skip";
        const errs = program.diagnostics.filter((d) => (d.stage ?? "gcode") === s && d.severity === "error").length;
        return (
          <div key={s} className="flex items-center gap-1.5">
            {i > 0 && <span className={cn("h-px w-4", state === "skip" ? "bg-line" : "bg-line-strong")} />}
            <span
              className={cn(
                "inline-flex h-6 items-center gap-1.5 rounded-full border px-2 text-xs font-medium",
                state === "ok" && "border-line-strong text-muted",
                state === "fail" && "border-bad/50 bg-bad/10 text-bad",
                state === "skip" && "border-dashed border-line text-faint",
                state === "busy" && "border-accent/50 text-fg",
              )}
            >
              {state === "ok" ? (
                <CheckCircle2 className="size-3.5 text-good" />
              ) : state === "fail" ? (
                <OctagonX className="size-3.5" />
              ) : state === "busy" ? (
                <Loader2 className="size-3.5 animate-spin text-accent" />
              ) : null}
              {STAGE_LABEL[s]}
              {state === "fail" && errs > 0 && <span className="tnum">· {errs}</span>}
              {state === "skip" && <span className="text-2xs">{robotUnchecked ? "not checked" : "not run"}</span>}
              {state === "busy" && <span className="text-2xs text-muted">planning</span>}
              {s === "robot" && state === "ok" && program.robot?.model?.status !== "verified" && (
                <span className="text-2xs text-warn">nominal model</span>
              )}
            </span>
          </div>
        );
      })}
    </div>
  );
}

function Row({ d, count, active, program }: { d: Diagnostic; count: number; active: boolean; program: ProgramView }) {
  const clickable = d.line != null;
  // grouped robot issue: show the line range it covers
  const lastLine = d.stage === "robot" && d.line != null ? (derive(program).robot.issueLastLine.get(d.line) ?? null) : null;
  const pick = () => {
    select(d.line, "problems");
    if (d.stage === "robot" && d.line != null && useApp.getState().view.showRobot) {
      const i = derive(program).robot.issueSampleByLine.get(d.line);
      if (i != null) {
        setPlaying(false);
        setPlaybackIndex(i);
      }
    }
  };
  return (
    <li>
      <div
        role={clickable ? "button" : undefined}
        tabIndex={clickable ? 0 : undefined}
        onClick={clickable ? pick : undefined}
        onKeyDown={clickable ? (e) => (e.key === "Enter" || e.key === " ") && pick() : undefined}
        className={cn(
          "group grid grid-cols-[16px_1fr_auto] items-start gap-x-2.5 border-b border-line/60 px-4 py-2",
          clickable && "cursor-pointer hover:bg-hover/60",
          active && "bg-select/10 shadow-[inset_2px_0_0_rgb(var(--select))]",
        )}
      >
        <SeverityIcon severity={d.severity} className="mt-0.5" />
        <div className="min-w-0">
          <div className="flex flex-wrap items-baseline gap-x-2">
            <span className="text-sm text-fg">{d.message}</span>
            {count > 1 && <span className="text-xs text-muted">+{count - 1} more on this line</span>}
          </div>
          <div className="mt-0.5 flex min-w-0 items-center gap-2 text-xs">
            <span className="font-mono font-medium text-muted">{d.code}</span>
            {d.stage && <span className="text-2xs uppercase tracking-wide text-faint">{d.stage}</span>}
            {d.text && <span className="truncate font-mono text-faint">{d.text.trim()}</span>}
          </div>
        </div>
        {d.line != null ? (
          <div className="flex items-center gap-1">
            <span className="rounded border border-line-strong px-1.5 font-mono text-xs text-fg tnum">
              L{d.line}
              {lastLine != null && `–L${lastLine}`}
            </span>
            <Tooltip content="Show in G-code">
              <button
                aria-label={`Show line ${d.line} in G-code`}
                onClick={(e) => {
                  e.stopPropagation();
                  select(d.line, "problems");
                  setTab("gcode");
                }}
                className="rounded p-0.5 text-muted opacity-0 hover:bg-hover hover:text-fg focus:opacity-100 group-hover:opacity-100"
              >
                <ArrowUpRight className="size-3.5" />
              </button>
            </Tooltip>
          </div>
        ) : (
          <span className="text-2xs text-faint">no line</span>
        )}
      </div>
    </li>
  );
}

export function ProblemsPanel({ program }: { program: ProgramView }) {
  const sel = useApp((s) => s.selection);
  const diags = program.diagnostics;
  const groups = ORDER.map((sev) => ({ sev, items: groupDiagnostics(diags.filter((d) => d.severity === sev)) })).filter((g) => g.items.length);

  return (
    <div className="flex h-full flex-col">
      <div className="flex shrink-0 items-center gap-4 border-b border-line px-4 py-2">
        <StageTrack program={program} />
        <div className="ml-auto text-sm">
          {isPlanning(program) ? (
            <PlanningNote what="export opens when it is done" />
          ) : program.ok ? (
            <span className="text-muted">All stages passed · output is still unverified (see Checks)</span>
          ) : (
            <span className="font-medium text-bad">Export is blocked until the errors are fixed</span>
          )}
        </div>
      </div>
      {groups.length === 0 ? (
        <PanelEmpty
          icon={<CheckCircle2 className="text-good" />}
          title="No errors or warnings"
          body="Config, G-code and plan stages reported nothing. This does not make the program robot-ready: reachability and collisions are not checked."
        />
      ) : (
        <div className="min-h-0 flex-1 overflow-y-auto scrollbar-thin">
          {groups.map((g) => (
            <section key={g.sev}>
              <h3 className="sticky top-0 z-[1] flex items-center gap-2 border-b border-line bg-panel px-4 py-1.5">
                <span className="caps">{TITLE[g.sev]}</span>
                <CountPill n={g.items.reduce((a, x) => a + x.count, 0)} tone={g.sev === "error" ? "bad" : g.sev === "warning" ? "warn" : "info"} />
              </h3>
              <ul>
                {g.items.map(({ d, count }, i) => (
                  <Row key={`${d.code}-${d.line}-${i}`} d={d} count={count} program={program} active={d.line != null && d.line === sel.line} />
                ))}
              </ul>
            </section>
          ))}
        </div>
      )}
    </div>
  );
}
