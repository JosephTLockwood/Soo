import { ChevronRight, Flame, FolderOpen, Library, Save, SaveAll, SlidersHorizontal } from "lucide-react";
import { useEffect, useRef, useState } from "react";
import type { ConfigView, ProgramView } from "@/api/types";
import { cn } from "@/lib/cn";
import { configLabel } from "@/lib/format";
import { robotStatusText } from "@/lib/robot";
import { openConfig, putSettings, saveConfig, useApp, useProgram } from "@/store/app";
import { JointReadout } from "@/components/viewport/RobotOverlay";
import { Button, IconButton } from "@/components/ui/button";
import { Field, Input, Select, Switch } from "@/components/ui/controls";
import { SeverityIcon, StatusBadge } from "@/components/ui/badges";
import { Tooltip } from "@/components/ui/tooltip";
import { ConfigStatusSummary } from "@/components/panels/ChecksPanel";
import { RobotPickerDialog, useRobotSource } from "./RobotPicker";
import { TorchPickerDialog, useTorchSource } from "./TorchPicker";
import { parseNumber } from "./schema";
import { SectionCard } from "./SectionCard";
import { PlatePanel } from "./PlatePanel";

function SettingsCard({ config, open, onToggle }: { config: ConfigView; open: boolean; onToggle: () => void }) {
  const errors = useApp((s) => s.settingsErrors);
  const [tol, setTol] = useState(String(config.gcode.arc_chord_tolerance_mm));
  const [maxm, setMaxm] = useState(String(config.krl.max_motions_per_module));
  const timer = useRef<ReturnType<typeof setTimeout>>();
  const editing = useRef(false);

  useEffect(() => {
    if (editing.current) return;
    setTol(String(config.gcode.arc_chord_tolerance_mm));
    setMaxm(String(config.krl.max_motions_per_module));
  }, [config.gcode.arc_chord_tolerance_mm, config.krl.max_motions_per_module]);

  const debounced = (fn: () => Promise<void>) => {
    editing.current = true;
    clearTimeout(timer.current);
    timer.current = setTimeout(async () => {
      await fn();
      editing.current = false;
    }, 650);
  };
  const tolN = parseNumber(tol);
  const maxN = parseNumber(maxm);

  return (
    <div className={cn("border-b border-line", open && "bg-raised/40")}>
      <button onClick={onToggle} aria-expanded={open} className="flex w-full items-start gap-2 px-3 py-2.5 text-left hover:bg-hover/50">
        <ChevronRight className={cn("mt-0.5 size-4 shrink-0 text-faint transition-transform", open && "rotate-90 text-muted")} />
        <div className="min-w-0 flex-1">
          <div className="text-sm font-medium text-fg">Conversion settings</div>
          {!open && (
            <div className="truncate font-mono text-2xs text-faint tnum">
              arc tol {config.gcode.arc_chord_tolerance_mm} mm · {config.krl.max_motions_per_module} motions/module
            </div>
          )}
        </div>
        <SlidersHorizontal className="mt-0.5 size-3.5 text-faint" />
      </button>
      {open && (
        <div className="space-y-3.5 px-3 pb-4 pl-9">
          <p className="text-xs text-muted">[gcode] and [krl] settings. These change how the file is read and split, not the cell.</p>
          <div className="rounded-md border border-line bg-sunken px-2.5 py-2">
            <Switch
              checked={config.gcode.assume_mm_if_no_units}
              onCheckedChange={(v) => void putSettings({ gcode: { assume_mm_if_no_units: v } })}
              label={<span className="text-xs">Assume mm when the file has no G20/G21</span>}
            />
            <p className="mt-1 pl-10 text-2xs text-faint">Off (recommended): a file without units is an error.</p>
          </div>
          <div className="grid grid-cols-2 gap-2">
            <Field label="Arc chord tolerance" unit="mm" htmlFor="set-tol" error={tolN === null ? "Not a number" : null}>
              <Input
                id="set-tol"
                value={tol}
                inputMode="decimal"
                className="text-right font-mono tnum"
                invalid={tolN === null}
                onChange={(e) => {
                  setTol(e.target.value);
                  const v = parseNumber(e.target.value);
                  if (typeof v === "number") debounced(() => putSettings({ gcode: { arc_chord_tolerance_mm: v } }));
                }}
              />
            </Field>
            <Field label="Dwell P units" htmlFor="set-dwell">
              <Select
                ariaLabel="Dwell P units"
                value={config.gcode.dwell_p_units}
                onChange={(v) => void putSettings({ gcode: { dwell_p_units: v } })}
                options={[
                  { value: "unknown", label: "unknown", hint: "G4 is an error" },
                  { value: "s", label: "seconds" },
                  { value: "ms", label: "milliseconds" },
                ]}
              />
            </Field>
          </div>
          <Field label="Max motions per KRL module" htmlFor="set-max" error={maxN === null ? "Not a number" : null} hint="Larger programs are split into part modules">
            <Input
              id="set-max"
              value={maxm}
              inputMode="numeric"
              className="text-right font-mono tnum"
              invalid={maxN === null}
              onChange={(e) => {
                setMaxm(e.target.value);
                const v = parseNumber(e.target.value);
                if (typeof v === "number") debounced(() => putSettings({ krl: { max_motions_per_module: v } }));
              }}
            />
          </Field>
          {errors.length > 0 && (
            <ul role="alert" className="space-y-1 rounded-md border border-bad/40 bg-bad/10 px-2.5 py-2">
              {errors.map((d, i) => (
                <li key={i} className="flex gap-2 text-xs text-fg">
                  <SeverityIcon severity={d.severity} className="mt-px size-3" />
                  {d.message}
                </li>
              ))}
            </ul>
          )}
        </div>
      )}
    </div>
  );
}

type Group = "plate" | "robot" | "cell";
const GROUPS_KEY = "arc3d.sidebarGroups";

/** Which sidebar groups are open; remembered per viewer. All open by default. */
function useGroups() {
  const [open, setOpen] = useState<Record<Group, boolean>>(() => {
    try {
      return { plate: true, robot: true, cell: true, ...JSON.parse(localStorage.getItem(GROUPS_KEY) ?? "{}") };
    } catch {
      return { plate: true, robot: true, cell: true };
    }
  });
  const toggle = (g: Group) =>
    setOpen((o) => {
      const next = { ...o, [g]: !o[g] };
      try {
        localStorage.setItem(GROUPS_KEY, JSON.stringify(next));
      } catch {
        /* per-viewer convenience only */
      }
      return next;
    });
  return [open, toggle] as const;
}

function GroupToggle({ title, open, onToggle, controls }: { title: string; open: boolean; onToggle: () => void; controls: string }) {
  return (
    <button onClick={onToggle} aria-expanded={open} aria-controls={controls} className="-ml-1 flex items-center gap-1 rounded px-1 hover:bg-hover/60">
      <ChevronRight className={cn("size-3.5 text-faint transition-transform", open && "rotate-90 text-muted")} />
      <span className="caps">{title}</span>
    </button>
  );
}

function RobotGroup({ program, config, open, onToggle }: { program: ProgramView | null; config: ConfigView; open: boolean; onToggle: () => void }) {
  const robot = program?.robot;
  const status = program ? robotStatusText(robot) : { tone: "muted" as const, text: "Load a G-code file to simulate the robot" };
  const hasSamples = robot?.status === "checked" && robot.samples.length > 0;
  const tone = status.tone === "bad" ? "text-bad" : status.tone === "warn" ? "text-warn" : "text-muted";
  const section = config.sections.find((s) => s.name === "robot");
  const source = useRobotSource(section);
  const [picker, setPicker] = useState(false);
  const tool = config.sections.find((s) => s.name === "tool");
  const torch = useTorchSource(tool);
  const [torchPicker, setTorchPicker] = useState(false);
  const values = section?.values ?? {};
  const name = section && section.status !== "unknown" && typeof values.name === "string" ? values.name : "No robot model";
  return (
    <section className="shrink-0 border-b border-line px-4 py-3" aria-label="Robot">
      <div className="flex min-w-0 items-center gap-2">
        <GroupToggle title="Robot" open={open} onToggle={onToggle} controls="sidebar-robot" />
        {!open && <span className="min-w-0 flex-1 truncate text-xs font-medium text-fg">{name}</span>}
        {section && (
          <Button size="sm" variant="ghost" className="ml-auto h-6 shrink-0 px-2" onClick={() => setPicker(true)}>
            <Library />
            Change robot…
          </Button>
        )}
      </div>
      <div id="sidebar-robot" className="mt-1.5 space-y-2">
        {open && (
          <div className="min-w-0">
            <div className="flex min-w-0 items-center gap-1.5">
              <span className="truncate text-sm font-medium text-fg">{name}</span>
              {section && <StatusBadge status={section.status} compact />}
            </div>
            <Tooltip content={source.text}>
              <p className="truncate text-2xs text-faint" data-testid="robot-source">
                {source.text}
              </p>
            </Tooltip>
            {tool && (
              <div className="mt-1 flex min-w-0 items-center gap-1.5 text-xs">
                <Flame className="size-3 shrink-0 text-faint" />
                <span className="min-w-0 flex-1 truncate text-muted" title={torch.torch?.name ?? torch.id ?? undefined}>
                  {torch.torch?.name ?? torch.id ?? "No torch model (TCP line)"}
                </span>
                <button onClick={() => setTorchPicker(true)} className="shrink-0 text-2xs text-accent hover:underline">
                  Change torch…
                </button>
              </div>
            )}
          </div>
        )}
        <p className={cn("text-xs leading-snug", tone, !open && "truncate")}>{status.text}</p>
        {open && hasSamples && program && <JointReadout program={program} />}
      </div>
      {section && <RobotPickerDialog open={picker} onOpenChange={setPicker} section={section} />}
      {tool && <TorchPickerDialog open={torchPicker} onOpenChange={setTorchPicker} section={tool} />}
    </section>
  );
}

export function ConfigSidebar() {
  const config = useApp((s) => s.session?.config);
  const plate = useApp((s) => s.session?.plate ?? null);
  const mock = useApp((s) => s.mock);
  const program = useProgram();
  const [open, setOpen] = useState<Set<string>>(new Set());
  const [groups, toggleGroup] = useGroups();
  if (!config) return null;
  const toggle = (n: string) =>
    setOpen((o) => {
      const next = new Set(o);
      if (next.has(n)) next.delete(n);
      else next.add(n);
      return next;
    });
  const name = configLabel(config.path);
  return (
    <aside className="flex shrink-0 flex-col border-r border-line bg-panel" style={{ width: "var(--sidebar-w)" }} aria-label="Robot and cell configuration">
      {plate && <PlatePanel plate={plate} open={groups.plate} onToggle={() => toggleGroup("plate")} />}
      <RobotGroup program={program} config={config} open={groups.robot} onToggle={() => toggleGroup("robot")} />
      <div className={cn("shrink-0 space-y-3 px-4 pt-3.5", groups.cell ? "border-b border-line pb-4" : "pb-3")}>
        <div className="flex items-start gap-2">
          <div className="min-w-0 flex-1">
            <GroupToggle title="Cell config" open={groups.cell} onToggle={() => toggleGroup("cell")} controls="sidebar-cell" />
            <Tooltip content={config.path ?? "Built-in mock example config. Save as… to write it to a file."}>
              <div className="mt-1 flex min-w-0 items-center gap-1.5">
                <span className="truncate text-sm font-medium text-fg">{name}</span>
                {config.dirty && <span className="size-1.5 shrink-0 rounded-full bg-warn" aria-label="Unsaved changes" />}
              </div>
            </Tooltip>
          </div>
          <div className="flex items-center">
            <IconButton label="Open config…" size="icon-sm" onClick={() => void openConfig()}>
              <FolderOpen />
            </IconButton>
            <IconButton label={config.path ? "Save config" : "Save config as…"} shortcut="Ctrl S" size="icon-sm" onClick={() => void saveConfig(false)} disabled={!config.dirty && !!config.path}>
              <Save />
            </IconButton>
            <IconButton label="Save as…" size="icon-sm" onClick={() => void saveConfig(true)}>
              <SaveAll />
            </IconButton>
          </div>
        </div>
        {groups.cell && <ConfigStatusSummary config={config} compact />}
        {groups.cell && config.dirty && <p className="text-xs text-faint">Edits apply to this session now. Save to keep them in a .toml file.</p>}
      </div>
      {groups.cell && config.diagnostics.length > 0 && (
        <ul className="shrink-0 space-y-1 border-b border-line bg-bad/[0.06] px-3 py-2">
          {config.diagnostics.map((d, i) => (
            <li key={i} className="flex gap-2 text-xs text-fg">
              <SeverityIcon severity={d.severity} className="mt-px size-3" />
              <span>
                {d.message} <span className="font-mono text-2xs text-muted">{d.code}</span>
              </span>
            </li>
          ))}
        </ul>
      )}
      <div id="sidebar-cell" className="min-h-0 flex-1 overflow-y-auto scrollbar-thin" hidden={!groups.cell}>
        {config.sections.map((s) => (
          <SectionCard key={s.name} section={s} open={open.has(s.name)} onToggle={() => toggle(s.name)} />
        ))}
        <SettingsCard config={config} open={open.has("__settings")} onToggle={() => toggle("__settings")} />
        <p className="px-4 py-3 text-xs leading-relaxed text-faint">
          Never invent machine values. Unknown values stay unknown; mock values are examples for preview output only.
          {mock && " Demo data: no back end is connected and nothing is written to disk."}
        </p>
      </div>
    </aside>
  );
}
