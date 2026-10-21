import { CircleCheck, FlaskConical, MousePointerClick, OctagonX, X } from "lucide-react";
import type { ProgramView } from "@/api/types";
import { cn } from "@/lib/cn";
import { configLabel, duration, int, length, todayIso } from "@/lib/format";
import { derive, select, setTab, useApp } from "@/store/app";
import { robotStatusText } from "@/lib/robot";

function useStatValues(program: ProgramView) {
  const s = program.stats;
  const weld = length(s.weld_length_mm);
  const travel = length(s.travel_length_mm);
  const t = duration(s.est_time_s);
  return [
    { k: "moves", label: "Moves", value: int(s.moves) },
    { k: "beads", label: "Beads", value: int(s.beads) },
    { k: "layers", label: "Layers", value: int(s.layers) },
    { k: "weld", label: "Weld", value: weld.value, unit: weld.unit, tip: "Total deposit path length" },
    { k: "travel", label: "Travel", value: travel.value, unit: travel.unit, tip: "Non-weld path length (G0 + non-deposit G1)" },
    {
      k: "time",
      label: "Est. time",
      value: s.est_time_s == null ? "—" : t.value,
      unit: t.unit,
      tip: s.est_time_s == null ? "Not available: the plan stage did not run" : "Path length ÷ $VEL.CP. Ignores acceleration, dwell and arc start/stop.",
    },
  ] as { k: string; label: string; value: string; unit?: string; tip?: string }[];
}

export function SelectionInfo({ program, compact }: { program: ProgramView; compact?: boolean }) {
  const sel = useApp((s) => s.selection);
  if (sel.line == null) {
    return (
      <div className="flex items-center gap-1.5 whitespace-nowrap text-xs text-faint">
        <MousePointerClick className="size-3.5" /> Click a move or a line to select
      </div>
    );
  }
  const d = derive(program);
  const n = d.byLine.get(sel.line)?.length ?? 0;
  const text = (d.lines[sel.line - 1] ?? "").trim();
  return (
    <div className="flex min-w-0 items-center gap-2">
      <span className="size-2 shrink-0 rounded-full bg-select" />
      <span className="font-mono text-xs font-semibold text-fg">L{sel.line}</span>
      <span className={cn("min-w-0 truncate font-mono text-xs text-muted", compact ? "max-w-[180px]" : "max-w-[260px]")}>{text}</span>
      <span className="shrink-0 text-xs text-faint">{n === 0 ? "no motion" : n === 1 ? "1 move" : `${n} moves`}</span>
      <button aria-label="Clear selection" onClick={() => select(null, "viewport")} className="rounded p-0.5 text-faint hover:bg-hover hover:text-fg">
        <X className="size-3.5" />
      </button>
    </div>
  );
}

/** Program, figures and status as an engineering-drawing title block in the corner of the view. */
export function TitleBlock({ program }: { program: ProgramView }) {
  const stats = useStatValues(program);
  const cfg = useApp((s) => s.session?.config);
  const ortho = useApp((s) => s.view.ortho);
  const robot = robotStatusText(program.robot);
  const errors = program.diagnostics.filter((d) => d.severity === "error").length;
  const cell = (label: string, value: React.ReactNode, cls?: string) => (
    <div className={cn("min-w-0 px-2 py-1", cls)}>
      <div className="caps !text-faint">{label}</div>
      <div className="truncate font-mono text-xs text-fg tnum">{value}</div>
    </div>
  );
  const st = (k: string) => stats.find((s) => s.k === k)!;
  const fmt = (k: string) => `${st(k).value}${st(k).unit ? " " + st(k).unit : ""}`;
  return (
    <div className="pointer-events-auto w-[372px] border-l border-t border-rule bg-raised text-fg">
      <div className="grid grid-cols-[1fr_auto] divide-x divide-rule/60 border-b border-rule/60">
        <div className="min-w-0 px-2 py-1.5">
          <div className="caps !text-faint">Program</div>
          <div className="truncate text-sm font-semibold">{program.name}</div>
        </div>
        <button
          onClick={() => setTab("problems")}
          className={cn("flex w-[112px] flex-col justify-center px-2 text-left", errors ? "text-bad" : "text-fg")}
        >
          <span className="caps !text-faint">Status</span>
          <span className="flex items-center gap-1 font-mono text-xs font-semibold">
            {errors ? <OctagonX className="size-3.5" /> : <CircleCheck className="size-3.5 text-good" />}
            {errors ? `${errors} ERRORS` : "PASSED"}
          </span>
        </button>
      </div>
      <div className="grid grid-cols-3 divide-x divide-rule/60 border-b border-rule/60">
        {cell("Moves", st("moves").value)}
        {cell("Beads", st("beads").value)}
        {cell("Layers", st("layers").value)}
      </div>
      <div className="grid grid-cols-3 divide-x divide-rule/60 border-b border-rule/60">
        {cell("Weld", fmt("weld"))}
        {cell("Travel", fmt("travel"))}
        {cell("Est. time", fmt("time"))}
      </div>
      <div className="border-b border-rule/60 px-2 py-1">
        <div className="caps !text-faint">Robot check</div>
        <div className={cn("truncate font-mono text-xs", robot.tone === "bad" ? "text-bad" : robot.tone === "warn" ? "text-warn" : "text-muted")}>
          {robot.text}
        </div>
      </div>
      <div className="grid grid-cols-[1fr_auto] divide-x divide-rule/60 border-b border-rule/60">
        {cell("Config", cfg ? configLabel(cfg.path) : "—")}
        {cell("Units · view", `mm · ${ortho ? "ortho" : "persp."}`, "w-[112px]")}
      </div>
      <div className="grid grid-cols-[1fr_auto] divide-x divide-rule/60">
        <div className="flex min-w-0 items-center gap-1.5 px-2 py-1.5 font-mono text-2xs font-semibold text-warn">
          <FlaskConical className="size-3.5 shrink-0" />
          MOCK · UNVERIFIED KRL
        </div>
        {cell("Date", todayIso(), "w-[112px]")}
      </div>
    </div>
  );
}
