import { Download, FileCode2, FileUp, FlaskConical, Monitor, Moon, Settings2, SlidersHorizontal, Sun } from "lucide-react";
import { useState } from "react";
import { SettingsDialog } from "@/components/SettingsDialog";
import { APP_ICON_URL, APP_NAME, APP_TAGLINE, PROJECT_NAME } from "@/brand";
import { configLabel, formatElapsed } from "@/lib/format";
import { cn } from "@/lib/cn";
import type { ThemeMode } from "@/theme";
import { openProgram, setExportOpen, setThemeMode, useApp } from "@/store/app";
import { Button, IconButton } from "@/components/ui/button";
import { Segmented } from "@/components/ui/controls";
import { Tooltip } from "@/components/ui/tooltip";

export function AppIcon({ size = 24, className }: { size?: number; className?: string }) {
  return <img src={APP_ICON_URL} width={size} height={size} alt="" aria-hidden className={cn("shrink-0 select-none", className)} draggable={false} />;
}

export function OutputClassPill() {
  return (
    <Tooltip
      content={
        <span className="block max-w-[300px] leading-snug">
          Every export is offline-generated, unverified KRL. Check it in simulation and on the controller before it runs.
          Reachability and collisions are not checked.
        </span>
      }
    >
      <div
        role="status"
        className="inline-flex h-7 shrink-0 select-none items-center gap-1.5 whitespace-nowrap rounded-full border border-warn/50 px-2.5 font-mono text-2xs font-semibold tracking-wide text-warn"
      >
        <FlaskConical className="size-3.5" />
        MOCK · OFFLINE-GENERATED · UNVERIFIED
      </div>
    </Tooltip>
  );
}

/** A ring that fills with the fraction done, or spins when the phase has no count. */
function ProgressRing({ fraction }: { fraction: number | null }) {
  const r = 6;
  const c = 2 * Math.PI * r;
  const spinning = fraction == null;
  return (
    <svg viewBox="0 0 16 16" className={cn("size-4 shrink-0 -rotate-90", spinning && "animate-spin")} aria-hidden>
      <circle cx="8" cy="8" r={r} fill="none" stroke="rgb(var(--line-strong))" strokeWidth="2" />
      <circle
        cx="8"
        cy="8"
        r={r}
        fill="none"
        stroke="rgb(var(--accent))"
        strokeWidth="2"
        strokeLinecap="round"
        strokeDasharray={c}
        strokeDashoffset={spinning ? c * 0.7 : c * (1 - Math.min(1, Math.max(0, fraction)))}
        style={{ transition: spinning ? undefined : "stroke-dashoffset 300ms ease-out" }}
      />
    </svg>
  );
}

/**
 * What the back end is busy with: the phase, how far it is and for how long, from GET /api/progress.
 * The window stays usable meanwhile; the result appears when the job is done.
 */
export function ProgressPill() {
  const busy = useApp((s) => s.busy);
  const p = useApp((s) => s.progress);
  if (!busy) return null;
  const label = (p?.round && p.rounds ? `Round ${p.round}/${p.rounds} · ` : "") + (p?.label || busy.replace(/…$/, ""));
  const fraction = p?.fraction ?? null;
  const counted = fraction != null && p?.total ? `${(p.done ?? 0).toLocaleString()} of ${p.total.toLocaleString()}` : null;
  return (
    <Tooltip
      content={
        <span className="block max-w-[280px] leading-snug">
          {busy.replace(/…$/, "")}
          {p?.label && <> · {p.label}{counted && ` (${counted})`}</>}
          <span className="mt-1 block text-muted">You can keep looking around; the result appears when this is done.</span>
        </span>
      }
    >
      <div
        role="status"
        aria-live="polite"
        data-testid="progress-pill"
        className="inline-flex h-7 min-w-0 shrink select-none items-center gap-2 rounded-full border border-line-strong bg-raised px-2.5 text-xs"
      >
        <ProgressRing fraction={fraction} />
        <span className="truncate text-fg">{label}</span>
        {fraction != null && <span className="font-mono tabular-nums text-fg">{Math.floor(fraction * 100)}%</span>}
        {p?.elapsed_s != null && <span className="font-mono tabular-nums text-muted">· {formatElapsed(p.elapsed_s)}</span>}
      </div>
    </Tooltip>
  );
}

const MODES: { value: ThemeMode; label: string; tip: string; Icon: typeof Sun }[] = [
  { value: "system", label: "System", tip: "Follow the Windows light/dark setting", Icon: Monitor },
  { value: "light", label: "Light", tip: "Light: Blueprint", Icon: Sun },
  { value: "dark", label: "Dark", tip: "Dark: Graphite", Icon: Moon },
];

function ThemeModeSwitch() {
  const mode = useApp((s) => s.themeMode);
  return (
    <Segmented<ThemeMode>
      ariaLabel="Appearance"
      size="sm"
      value={mode}
      onChange={setThemeMode}
      options={MODES.map((m) => ({
        value: m.value,
        tooltip: m.tip,
        label: (
          <>
            <m.Icon aria-hidden />
            <span className="sr-only">{m.label}</span>
          </>
        ),
      }))}
    />
  );
}

export function TopBar() {
  const program = useApp((s) => s.session?.program);
  const config = useApp((s) => s.session?.config);
  const [settingsOpen, setSettingsOpen] = useState(false);
  return (
    <header className="relative flex shrink-0 items-center gap-4 border-b border-line bg-panel px-4" style={{ height: "var(--topbar-h)" }}>
      <div className="flex shrink-0 items-center gap-2.5">
        <AppIcon size={24} />
        <div className="flex items-baseline gap-2">
          <span className="wordmark whitespace-nowrap text-lg leading-none text-fg">{APP_NAME}</span>
          <span className="whitespace-nowrap text-xs text-faint">
            {PROJECT_NAME} · {APP_TAGLINE}
          </span>
        </div>
      </div>
      <div className="h-5 w-px shrink-0 bg-line" />
      <div className="flex min-w-0 items-center gap-4 text-sm">
        <Tooltip content={program?.path ?? program?.name ?? "No program loaded"}>
          <div className="flex min-w-0 items-center gap-1.5">
            <FileCode2 className="size-4 shrink-0 text-muted" />
            <span className={program ? "max-w-[220px] truncate font-medium text-fg" : "whitespace-nowrap text-faint"}>
              {program?.name ?? "No program"}
            </span>
          </div>
        </Tooltip>
        <Tooltip content={config?.path ?? "Built-in mock example config (not a file)"}>
          <div className="flex min-w-0 items-center gap-1.5">
            <Settings2 className="size-4 shrink-0 text-muted" />
            <span className="max-w-[190px] truncate text-muted">{config ? configLabel(config.path) : "—"}</span>
            {config?.dirty && <span className="size-1.5 shrink-0 rounded-full bg-warn" aria-label="Unsaved changes" />}
          </div>
        </Tooltip>
      </div>
      <ProgressPill />
      <div className="ml-auto flex shrink-0 items-center gap-2">
        <OutputClassPill />
        <div className="mx-1 h-5 w-px bg-line" />
        <Tooltip content="Open G-code, or a STEP / STL part to slice" shortcut="Ctrl O">
          <Button variant="ghost" onClick={() => void openProgram()}>
            <FileUp />
            Open…
          </Button>
        </Tooltip>
        <Tooltip content={program ? "Export KRL, report and config used" : "Load a G-code file first"} shortcut="Ctrl E">
          <span>
            <Button variant="primary" disabled={!program} onClick={() => setExportOpen(true)}>
              <Download />
              Export
            </Button>
          </span>
        </Tooltip>
        <IconButton label="Conversion settings" onClick={() => setSettingsOpen(true)}>
          <SlidersHorizontal />
        </IconButton>
        <ThemeModeSwitch />
      </div>
      <SettingsDialog open={settingsOpen} onOpenChange={setSettingsOpen} />
    </header>
  );
}
