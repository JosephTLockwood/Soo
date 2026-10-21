import { AlertTriangle, CircleCheck, CircleHelp, FlaskConical, Info, OctagonX } from "lucide-react";
import type { Severity, Status } from "@/api/types";
import { cn } from "@/lib/cn";

const STATUS: Record<Status, { label: string; cls: string; Icon: typeof CircleHelp }> = {
  unknown: { label: "Unknown", cls: "text-bad bg-bad/10", Icon: CircleHelp },
  mock: { label: "Mock", cls: "text-warn bg-warn/10", Icon: FlaskConical },
  verified: { label: "Verified", cls: "text-good bg-good/10", Icon: CircleCheck },
};

export function StatusBadge({ status, className, compact }: { status: Status; className?: string; compact?: boolean }) {
  const s = STATUS[status] ?? STATUS.unknown;
  return (
    <span
      className={cn(
        "inline-flex h-5 shrink-0 items-center gap-1 rounded px-1.5 text-2xs font-semibold uppercase tracking-wide",
        s.cls,
        className,
      )}
    >
      <s.Icon className="size-3" />
      {!compact && s.label}
    </span>
  );
}

export const statusColor: Record<Status, string> = { unknown: "bg-bad", mock: "bg-warn", verified: "bg-good" };

const SEV: Record<Severity, { Icon: typeof Info; cls: string; label: string }> = {
  error: { Icon: OctagonX, cls: "text-bad", label: "Error" },
  warning: { Icon: AlertTriangle, cls: "text-warn", label: "Warning" },
  info: { Icon: Info, cls: "text-info", label: "Info" },
};

export function SeverityIcon({ severity, className }: { severity: Severity; className?: string }) {
  const s = SEV[severity] ?? SEV.info;
  return <s.Icon aria-label={s.label} className={cn("size-3.5 shrink-0", s.cls, className)} />;
}

export const severityLabel = (s: Severity) => SEV[s]?.label ?? s;

export function CountPill({ n, tone }: { n: number; tone: "bad" | "warn" | "info" | "muted" }) {
  const cls = {
    bad: "bg-bad/15 text-bad",
    warn: "bg-warn/15 text-warn",
    info: "bg-info/15 text-info",
    muted: "bg-hover text-muted",
  }[tone];
  return (
    <span className={cn("inline-flex h-[18px] min-w-[18px] items-center justify-center rounded-full px-1.5 font-mono text-2xs font-semibold tnum", cls)}>
      {n}
    </span>
  );
}
