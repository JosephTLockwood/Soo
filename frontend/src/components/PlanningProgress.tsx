import { Loader2 } from "lucide-react";
import type { ProgramView } from "@/api/types";
import { formatElapsed } from "@/lib/format";
import { cn } from "@/lib/cn";
import { useApp } from "@/store/app";

/** The program is read and planned, but its robot planning (pose search, robot check, KRL) has
 * not finished: not an error, the analysis is still running (docs/API.md, Progress). */
export function isPlanning(program: ProgramView | null | undefined): boolean {
  return program?.analysis === "pending";
}

/** Live progress of the running job (GET /api/progress), for a pending program. */
function usePlanningProgress() {
  const busy = useApp((s) => s.busy);
  const p = useApp((s) => (busy ? s.progress : null));
  return {
    label: p?.label || busy?.replace(/…$/, "") || "Waiting for the robot planning",
    fraction: p?.fraction ?? null,
    round: p?.round ?? null,
    rounds: p?.rounds ?? null,
    elapsed: p?.elapsed_s != null ? formatElapsed(p.elapsed_s) : null,
  };
}

/** A progress bar: filled to the fraction, or a sliding stripe when the step has no count. */
function Bar({ fraction, className }: { fraction: number | null; className?: string }) {
  return (
    <div className={cn("relative h-1.5 overflow-hidden rounded-full bg-line", className)} aria-hidden>
      {fraction == null ? (
        <div className="absolute inset-y-0 w-1/3 animate-[planning-slide_1.4s_ease-in-out_infinite] rounded-full bg-accent" />
      ) : (
        <div
          className="h-full rounded-full bg-accent transition-[width] duration-300 ease-out"
          style={{ width: `${Math.round(Math.min(1, Math.max(0, fraction)) * 100)}%` }}
        />
      )}
    </div>
  );
}

/** One tick per repair round the planning may take: done, current, still possible. */
function RoundTicks({ round, rounds }: { round: number; rounds: number }) {
  return (
    <div className="flex gap-0.5" aria-hidden data-testid="round-ticks">
      {Array.from({ length: rounds }, (_, i) => (
        <span
          key={i}
          className={cn(
            "h-1.5 flex-1 rounded-sm",
            i + 1 < round ? "bg-accent" : i + 1 === round ? "animate-pulse bg-accent/60" : "bg-line",
          )}
        />
      ))}
    </div>
  );
}

/** Over the 3D view while the robot is being planned: which round, what step, how far, how long. */
export function PlanningBanner() {
  const { label, fraction, round, rounds, elapsed } = usePlanningProgress();
  return (
    <div role="status" aria-live="polite" data-testid="planning-banner" className="overlay pointer-events-auto w-[340px] px-3 py-2 text-sm">
      <div className="flex items-center gap-2">
        <Loader2 className="size-4 shrink-0 animate-spin text-accent" />
        <span className="font-medium text-fg">Planning the robot</span>
        {elapsed && <span className="ml-auto font-mono text-xs tabular-nums text-muted">{elapsed}</span>}
      </div>
      {round != null && rounds != null && (
        <div className="mt-2">
          <div className="mb-1 flex items-baseline text-xs">
            <span className="text-fg">
              Round {round} of at most {rounds}
            </span>
            <span className="ml-auto text-faint">stops at the first clean round</span>
          </div>
          <RoundTicks round={round} rounds={rounds} />
        </div>
      )}
      <div className="mt-2 flex items-baseline gap-2 text-xs">
        <span className="min-w-0 flex-1 truncate text-muted">{label}</span>
        {fraction != null && <span className="font-mono tabular-nums text-muted">{Math.floor(fraction * 100)}%</span>}
      </div>
      <Bar fraction={fraction} className="mt-1" />
      <div className="mt-1.5 text-xs text-faint">Export and the KRL open when it is done. You can keep looking around.</div>
    </div>
  );
}

/** One line for panels and dialogs: the planning is still running. */
export function PlanningNote({ what, className }: { what: string; className?: string }) {
  const { round, rounds } = usePlanningProgress();
  return (
    <span className={cn("inline-flex items-center gap-1.5 text-muted", className)}>
      <Loader2 className="size-3.5 shrink-0 animate-spin text-accent" />
      <span>
        Planning the robot{round != null && rounds != null ? ` (round ${round} of at most ${rounds})` : ""}: {what}
      </span>
    </span>
  );
}
