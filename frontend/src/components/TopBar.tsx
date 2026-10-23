import { Download, FileCode2, FileUp, FlaskConical, Monitor, Moon, Settings2, Sun } from "lucide-react";
import { APP_ICON_URL, APP_NAME, APP_TAGLINE, PROJECT_NAME } from "@/brand";
import { configLabel } from "@/lib/format";
import { cn } from "@/lib/cn";
import type { ThemeMode } from "@/theme";
import { openProgram, setExportOpen, setThemeMode, useApp } from "@/store/app";
import { Button } from "@/components/ui/button";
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
  const busy = useApp((s) => s.busy);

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
      {busy && <span className="truncate text-xs text-muted animate-pulse2">{busy}</span>}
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
        <ThemeModeSwitch />
      </div>
    </header>
  );
}
