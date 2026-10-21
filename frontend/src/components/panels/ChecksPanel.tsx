import { AlertTriangle, CircleCheck, FlaskConical, OctagonX } from "lucide-react";
import type { ConfigView, ProgramView, Status } from "@/api/types";
import { cn } from "@/lib/cn";
import { CountPill, StatusBadge, statusColor } from "@/components/ui/badges";

const LABELS: Record<string, string> = {
  gcode_parse: "G-code parse",
  speed_limits: "Speed limits",
  work_volume: "Work volume",
  reachability: "Reachability",
  joint_limits: "Joint limits",
  joint_speed: "Joint speed",
  as_built_collisions: "As-built",
  singularities: "Singularities",
  collisions: "Collisions",
  weld_io: "Weld I/O",
};

export function classifyCheck(v: string): "unchecked" | "failed" | "passed" | "mock" | "other" {
  if (/NOT (CHECKED|RUN)/i.test(v)) return "unchecked";
  if (/FAIL/i.test(v)) return "failed";
  if (/NOT VERIFIED/i.test(v)) return "mock";
  if (/^passed/i.test(v)) return "passed";
  if (/MOCK/i.test(v)) return "mock";
  return "other";
}

function CheckRow({ name, value }: { name: string; value: string }) {
  const c = classifyCheck(value);
  const [head, ...rest] = value.split(/(?=\()/);
  return (
    <li className="flex items-center gap-2.5 py-1.5">
      {c === "passed" ? (
        <CircleCheck className="size-4 shrink-0 text-good" />
      ) : c === "mock" ? (
        <FlaskConical className="size-4 shrink-0 text-warn" />
      ) : c === "failed" ? (
        <OctagonX className="size-4 shrink-0 text-bad" />
      ) : (
        <AlertTriangle className="size-4 shrink-0 text-bad" />
      )}
      <span className="w-[112px] shrink-0 text-sm text-fg">{LABELS[name] ?? name.replace(/_/g, " ")}</span>
      <span
        className={cn(
          "min-w-0 truncate text-xs",
          c === "unchecked" || c === "failed" ? "font-mono font-semibold text-bad" : c === "mock" ? "font-mono font-semibold text-warn" : "text-muted",
        )}
        title={value}
      >
        {head}
        {rest.length > 0 && <span className="font-sans font-normal text-faint"> {rest.join("")}</span>}
      </span>
    </li>
  );
}

function Column({ title, right, children }: { title: string; right?: React.ReactNode; children: React.ReactNode }) {
  return (
    <section className="flex min-h-0 flex-col">
      <h3 className="flex h-9 shrink-0 items-center gap-2 px-4">
        <span className="caps">{title}</span>
        <span className="ml-auto">{right}</span>
      </h3>
      <div className="min-h-0 flex-1 overflow-y-auto px-4 pb-3 scrollbar-thin">{children}</div>
    </section>
  );
}

export function ConfigStatusSummary({ config, compact }: { config: ConfigView; compact?: boolean }) {
  const counts: Record<Status, number> = { unknown: 0, mock: 0, verified: 0 };
  for (const s of config.sections) counts[s.status]++;
  const total = config.sections.length || 1;
  return (
    <div>
      <div className="flex h-1.5 overflow-hidden rounded-full bg-line">
        {(["verified", "mock", "unknown"] as Status[]).map((s) =>
          counts[s] ? <div key={s} className={cn(statusColor[s], "h-full")} style={{ width: `${(counts[s] / total) * 100}%` }} /> : null,
        )}
      </div>
      <div className={cn("mt-1.5 flex gap-3 text-xs text-muted tnum", compact && "gap-2.5")}>
        <span><span className="font-semibold text-good">{counts.verified}</span> verified</span>
        <span><span className="font-semibold text-warn">{counts.mock}</span> mock</span>
        <span><span className="font-semibold text-bad">{counts.unknown}</span> unknown</span>
      </div>
    </div>
  );
}

export function ChecksPanel({ program, config }: { program: ProgramView; config: ConfigView }) {
  const checks = Object.entries(program.checks);
  const unchecked = checks.filter(([, v]) => classifyCheck(v) === "unchecked").length;
  return (
    <div className="grid h-full grid-cols-[1fr_1.25fr_0.9fr] divide-x divide-line overflow-hidden">
      <Column title="Checks" right={unchecked > 0 && <span className="text-xs text-bad">{unchecked} not checked</span>}>
        {checks.length === 0 ? (
          <p className="text-sm text-muted">No checks reported.</p>
        ) : (
          <ul>
            {checks.map(([k, v]) => (
              <CheckRow key={k} name={k} value={v} />
            ))}
          </ul>
        )}
      </Column>
      <Column title="Production blockers" right={<CountPill n={program.production_blockers.length} tone={program.production_blockers.length ? "bad" : "muted"} />}>
        {program.production_blockers.length === 0 ? (
          <p className="text-sm text-muted">The back end reported no production blockers. The output is still offline-generated and unverified.</p>
        ) : (
          <ol className="space-y-1">
            {program.production_blockers.map((b, i) => (
              <li key={i} className="flex gap-2.5 text-sm text-fg">
                <span className="w-4 shrink-0 pt-px text-right font-mono text-xs text-faint tnum">{i + 1}</span>
                <span>{b}</span>
              </li>
            ))}
          </ol>
        )}
      </Column>
      <Column title="Config status">
        <ConfigStatusSummary config={config} />
        <ul className="mt-3 space-y-1.5">
          {config.sections.map((s) => (
            <li key={s.name} className="flex items-center gap-2 text-sm">
              <span className="min-w-0 flex-1 truncate text-fg">{s.title}</span>
              <StatusBadge status={s.status} />
            </li>
          ))}
        </ul>
      </Column>
    </div>
  );
}
