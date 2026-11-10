import { Activity, Loader2 } from "lucide-react";
import { isPlanning, PlanningNote } from "@/components/PlanningProgress";
import { useMemo } from "react";
import type { ProgramView } from "@/api/types";
import { cn } from "@/lib/cn";
import { num } from "@/lib/format";
import { jointSeries, polyline } from "@/lib/joints";
import { setPlaybackIndex, usePlayback } from "@/store/playback";
import { PanelEmpty } from "./PanelEmpty";

const W = 1000; // viewBox width; the svg stretches to the panel
const H = 64;

/** One joint over the path: its value, its limits (the band edges), and for A5 the singularity zone. */
function JointRow({ j, xs, ys, lim, bad, cursor, sing, warn }: {
  j: number;
  xs: Float64Array;
  ys: Float64Array;
  lim: [number, number];
  bad: Uint8Array;
  cursor: number | null;
  sing?: number;
  warn?: number;
}) {
  // scale to the limits (with a little room), so how close the path comes to them reads at a glance
  const pad = 0.05 * (lim[1] - lim[0]);
  const lo = lim[0] - pad, hi = lim[1] + pad;
  const y = (v: number) => H - ((v - lo) / (hi - lo)) * H;
  const pts = useMemo(() => polyline(xs, ys, W, H, lo, hi), [xs, ys, lo, hi]);
  let min = Infinity, max = -Infinity;
  for (const v of ys) {
    min = Math.min(min, v);
    max = Math.max(max, v);
  }
  const margin = Math.min(min - lim[0], lim[1] - max);
  const xmax = xs[xs.length - 1] || 1;
  const badX: number[] = [];
  for (let i = 0; i < bad.length; i++) if (!bad[i]) badX.push((xs[i] / xmax) * W);
  return (
    <div className="flex items-center gap-3">
      <div className="w-[118px] shrink-0">
        <div className="font-mono text-xs font-semibold text-fg">A{j + 1}</div>
        <div className="font-mono text-2xs text-muted tnum">
          {num(min, 1)}…{num(max, 1)}°
        </div>
        <div className={cn("font-mono text-2xs tnum", margin < 10 ? "text-warn" : "text-faint")}>
          {num(margin, 1)}° from limit
        </div>
      </div>
      <svg viewBox={`0 0 ${W} ${H}`} preserveAspectRatio="none" className="h-14 min-w-0 flex-1 overflow-visible" aria-label={`A${j + 1} along the path`}>
        <rect x={0} y={0} width={W} height={H} className="fill-sunken" />
        <line x1={0} x2={W} y1={y(lim[0])} y2={y(lim[0])} className="stroke-bad" strokeWidth={1} vectorEffect="non-scaling-stroke" strokeDasharray="4 3" />
        <line x1={0} x2={W} y1={y(lim[1])} y2={y(lim[1])} className="stroke-bad" strokeWidth={1} vectorEffect="non-scaling-stroke" strokeDasharray="4 3" />
        {sing != null && warn != null && (
          <>
            <rect x={0} width={W} y={y(warn)} height={Math.max(0, y(-warn) - y(warn))} className="fill-warn/15" />
            <rect x={0} width={W} y={y(sing)} height={Math.max(0, y(-sing) - y(sing))} className="fill-bad/25" />
          </>
        )}
        {badX.map((x, k) => (
          <line key={k} x1={x} x2={x} y1={0} y2={H} className="stroke-bad/40" strokeWidth={1} vectorEffect="non-scaling-stroke" />
        ))}
        <polyline points={pts} fill="none" className="stroke-accent" strokeWidth={1.5} vectorEffect="non-scaling-stroke" />
        {cursor != null && (
          <line x1={cursor} x2={cursor} y1={0} y2={H} className="stroke-fg" strokeWidth={1} vectorEffect="non-scaling-stroke" />
        )}
      </svg>
    </div>
  );
}

/** Joint readout over time for the checked (and, with free turns, optimised) path. */
export function JointsPanel({ program }: { program: ProgramView }) {
  const robot = program.robot;
  const series = useMemo(() => jointSeries(robot), [robot]);
  const index = usePlayback((s) => s.index);
  if (isPlanning(program))
    return (
      <PanelEmpty
        icon={<Loader2 className="animate-spin text-accent" />}
        title="Joint readout after the robot planning"
        body={<PlanningNote what="the joints are known once every move has its pose" />}
      />
    );
  if (!robot || !series || !robot.model) {
    return (
      <PanelEmpty
        icon={<Activity />}
        title="No joint readout"
        body={robot?.reason ? `The robot check did not run: ${robot.reason}.` : "The robot check needs a [robot] model."}
      />
    );
  }
  const xmax = series.x[series.x.length - 1] || 1;
  const cursor = index < series.x.length ? (series.x[index] / xmax) * W : null;
  const lims = robot.model.joint_limits_deg;
  const opt = robot.optimiser;
  const seek = (e: React.MouseEvent) => {
    const r = (e.currentTarget as HTMLElement).getBoundingClientRect();
    const target = ((e.clientX - r.left) / r.width) * xmax;
    let lo = 0, hi = series.x.length - 1;
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      if (series.x[mid] < target) lo = mid + 1;
      else hi = mid;
    }
    setPlaybackIndex(lo);
  };
  return (
    <div className="flex h-full flex-col overflow-y-auto px-4 py-2 scrollbar-thin">
      <div className="mb-2 flex flex-wrap items-baseline gap-x-4 gap-y-1 text-2xs text-muted">
        <span>
          A1–A6 along the path ({num(xmax / 1000, 2)} m of TCP travel), {robot.summary.branch}. Dashed: joint limits; red band on A5:
          wrist singularity, amber: warning; red ticks: samples with a problem. Click a chart to move the playback there.
        </span>
        {opt?.status === "optimised" && (
          <span className="text-fg">
            Turn about the wire chosen for {opt.free_moves} move(s): |A5| ≥ {num(opt.min_abs_a5_deg ?? 0, 1)}° (configured turn:{" "}
            {opt.configured_turn_min_abs_a5_deg == null ? "—" : `${num(opt.configured_turn_min_abs_a5_deg, 1)}°`})
            {opt.regrips ? ` · ${opt.regrips} regrip(s) between beads` : ""}
            {opt.no_pose?.length ? ` · ${opt.no_pose.length} move(s) without a passing pose` : ""}
          </span>
        )}
      </div>
      <div className="space-y-1.5" onClick={seek} role="presentation">
        {series.q.map((ys, j) => (
          <JointRow
            key={j}
            j={j}
            xs={series.x}
            ys={ys}
            lim={lims[j]}
            bad={series.ok}
            cursor={cursor}
            sing={j === 4 ? robot.model!.wrist_singularity_deg : undefined}
            warn={j === 4 ? robot.model!.wrist_warning_deg : undefined}
          />
        ))}
      </div>
      {opt?.tradeoffs && opt.tradeoffs.length > 0 && (
        <ul className="mt-2 list-disc space-y-0.5 pl-5 text-2xs text-muted">
          {opt.tradeoffs.map((t) => (
            <li key={t}>{t}</li>
          ))}
        </ul>
      )}
    </div>
  );
}
