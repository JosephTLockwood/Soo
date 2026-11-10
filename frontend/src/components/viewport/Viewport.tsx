import { Canvas } from "@react-three/fiber";
import { MoveDiagonal, OctagonX } from "lucide-react";
import { isPlanning, PlanningBanner } from "@/components/PlanningProgress";
import { Suspense, useEffect, useMemo, useRef, useState } from "react";
import type { ProgramView, RobotPreview } from "@/api/types";
import { cn } from "@/lib/cn";
import { categoryOf } from "@/lib/geometry";
import { num, plural } from "@/lib/format";
import { previewProgram } from "@/lib/preview";
import { cameraPreset, derive, setTab, setView, useApp, type CameraPreset } from "@/store/app";
import { Switch, Slider } from "@/components/ui/controls";
import { Tooltip } from "@/components/ui/tooltip";
import { StatusBadge } from "@/components/ui/badges";
import { SelectionInfo, TitleBlock } from "@/components/Stats";
import { PlaybackBar, RobotNotice, RobotToggle } from "./RobotOverlay";
import { useHover } from "./hover";
import { Scene } from "./Scene";

const PRESETS: { id: CameraPreset; label: string; key: string; tip: string }[] = [
  { id: "iso", label: "Iso", key: "1", tip: "Iso view" },
  { id: "top", label: "Top", key: "2", tip: "Top view" },
  { id: "front", label: "Front", key: "3", tip: "Front view" },
  { id: "fit", label: "Fit", key: "F", tip: "Fit the path to the view" },
  { id: "cell", label: "Cell", key: "4", tip: "Whole cell: table, work volume and robot base" },
];

function ViewButtons() {
  const ortho = useApp((s) => s.view.ortho);
  const btn = "h-7 rounded px-2.5 text-xs font-medium transition-colors hover:bg-hover hover:text-fg";
  return (
    <div className="overlay pointer-events-auto flex items-center p-0.5">
      {PRESETS.map((p) => (
        <Tooltip key={p.id} content={p.tip} shortcut={p.key}>
          <button onClick={() => cameraPreset(p.id)} className={cn(btn, "text-muted")}>
            {p.label}
          </button>
        </Tooltip>
      ))}
      <div className="mx-1 h-4 w-px bg-line" />
      {([false, true] as const).map((o) => (
        <Tooltip key={String(o)} content={o ? "Orthographic camera: no perspective, true proportions" : "Perspective camera"} shortcut="O">
          <button
            aria-pressed={ortho === o}
            onClick={() => setView({ ortho: o })}
            className={cn(btn, ortho === o ? "bg-hover text-fg" : "text-muted")}
          >
            {o ? "Ortho" : "Persp"}
          </button>
        </Tooltip>
      ))}
      <div className="mx-1 h-4 w-px bg-line" />
      <RobotToggle />
    </div>
  );
}

function LegendToggle({
  on,
  onChange,
  swatch,
  label,
  tip,
}: {
  on: boolean | null;
  onChange?: (v: boolean) => void;
  swatch: React.ReactNode;
  label: string;
  tip: string;
}) {
  const fixed = on === null;
  return (
    <Tooltip content={tip}>
      <button
        aria-pressed={fixed ? undefined : on}
        disabled={fixed}
        onClick={() => onChange?.(!on)}
        className={cn(
          "inline-flex h-7 items-center gap-2 whitespace-nowrap rounded px-2 text-xs transition-colors",
          fixed ? "cursor-default" : "hover:bg-hover",
          on === false ? "text-faint" : "text-fg",
        )}
      >
        <span className={cn("flex w-4 items-center justify-center", on === false && "opacity-30")}>{swatch}</span>
        {label}
      </button>
    </Tooltip>
  );
}

function Legend() {
  const view = useApp((s) => s.view);
  const program = useApp((s) => s.session?.program);
  const plate = useApp((s) => s.session?.plate);
  const hasAxes = !!program?.moves.some((m) => m.tool_axis);
  const hasHeat = !!plate?.overhang?.lines.length;
  return (
    <div className="overlay pointer-events-auto flex min-w-0 flex-wrap items-center justify-end p-0.5">
      <LegendToggle on={null} label="Weld" tip="Deposit moves (between the configured on/off markers)" swatch={<span className="h-[3px] w-4 rounded-full bg-weld" />} />
      <LegendToggle
        on={view.showTravel}
        onChange={(v) => setView({ showTravel: v })}
        label="Travel"
        tip="Non-weld G1/G2/G3 moves (arc off). Click to hide."
        swatch={<span className="h-[2px] w-4 rounded-full bg-travel" />}
      />
      <LegendToggle
        on={view.showRapids}
        onChange={(v) => setView({ showRapids: v })}
        label="Rapid"
        tip="G0 rapids (arc off). Click to hide."
        swatch={<span className="h-0 w-4 border-t-[1.5px] border-dashed border-rapid" />}
      />
      <LegendToggle
        on={view.showEvents}
        onChange={(v) => setView({ showEvents: v })}
        label="On/off"
        tip="Deposit on (green ring) and off (red dot). A red dot inside a green ring: the bead starts and ends at the same point. Click to hide."
        swatch={
          <span className="flex items-center gap-0.5">
            <span className="size-2 rounded-full border-[1.5px] border-on" />
            <span className="size-1.5 rounded-full bg-off" />
          </span>
        }
      />
      <LegendToggle
        on={view.showVolume}
        onChange={(v) => setView({ showVolume: v })}
        label="Cell"
        tip="Work volume ([limits]), table and robot base. Click to hide."
        swatch={<span className="size-2.5 rounded-[2px] border border-faint" />}
      />
      {hasAxes && (
        <LegendToggle
          on={view.showToolAxis}
          onChange={(v) => setView({ showToolAxis: v })}
          label="Torch axis"
          tip="A short tick along the tool axis (from the wire tip up the torch) on weld moves that set one (TX TY TZ). Click to hide."
          swatch={<span className="h-3 w-0 border-l-[1.5px] border-accent" />}
        />
      )}
      {hasHeat && (
        <LegendToggle
          on={view.heatMap}
          onChange={(v) => setView({ heatMap: v })}
          label="Overhang"
          tip="Colour welds by overhang (growth direction from vertical): teal supported, amber near the [deposition] limit of the weld position, red beyond it or with nothing below. Click to switch."
          swatch={<span className="h-[3px] w-4 rounded-full bg-gradient-to-r from-[#2e9e85] via-[#f2bf33] to-[#e02929]" />}
        />
      )}
    </div>
  );
}

function LayerBar({ program }: { program: ProgramView }) {
  const view = useApp((s) => s.view);
  const n = program.layers.length;
  if (n === 0) return null;
  const max = view.layerMax ?? n - 1;
  const layer = program.layers[Math.min(max, n - 1)];
  const all = view.layerMax == null;
  return (
    <div className="overlay pointer-events-auto flex w-[min(520px,100%)] items-center gap-3 px-3 py-1.5">
      <div className="w-[112px] shrink-0">
        <div className="text-xs text-fg tnum">
          {view.layerOnly ? "Layer " : "Layers 1–"}
          {max + 1} <span className="text-muted">of {n}</span>
        </div>
        <div className="font-mono text-2xs text-muted tnum">Z {num(layer?.z ?? 0, 2)} mm</div>
      </div>
      <Slider
        label="Highest visible layer"
        value={max}
        min={0}
        max={Math.max(0, n - 1)}
        onValueChange={(v) => setView({ layerMax: v === n - 1 && !view.layerOnly ? null : v })}
        className="flex-1"
      />
      <Switch
        checked={view.layerOnly}
        onCheckedChange={(v) => setView({ layerOnly: v, layerMax: v ? max : all ? null : max })}
        label={<span className="whitespace-nowrap text-xs">Only this layer</span>}
      />
      <button
        disabled={all && !view.layerOnly}
        onClick={() => setView({ layerMax: null, layerOnly: false })}
        className="rounded px-1.5 py-1 text-xs font-medium text-fg hover:bg-hover disabled:text-faint disabled:hover:bg-transparent"
      >
        All
      </button>
    </div>
  );
}

function HoverTip({ program, width, height }: { program: ProgramView; width: number; height: number }) {
  const { id, x, y } = useHover();
  if (id == null) return null;
  const m = program.moves[id];
  if (!m) return null;
  const d = derive(program);
  const cat = categoryOf(m);
  const text = (d.lines[m.line - 1] ?? "").trim();
  const kind = cat === "weld" ? "Weld" : cat === "rapid" ? "Rapid G0" : "Travel";
  const rows: [string, string][] = [
    ["Kind", `${kind}${m.kind === "arc" ? " · arc piece" : ""}`],
    ["Feed", m.feed_mm_min != null ? `${num(m.feed_mm_min, 0)} mm/min` : "— (rapid)"],
    ["$VEL.CP", m.vel_m_s != null ? `${num(m.vel_m_s, 4)} m/s` : "— (not planned)"],
    ["Bead", m.bead != null ? `#${m.bead}` : "—"],
    ["Layer", m.layer != null ? `${m.layer + 1} · Z ${num(program.layers[m.layer]?.z ?? m.end[2], 2)} mm` : "—"],
  ];
  return (
    <div
      className="overlay pointer-events-none absolute z-30 w-[260px] animate-fade-in !bg-raised shadow-pop"
      style={{ left: x + 276 > width ? x - 276 : x + 16, top: y + 190 > height ? y - 186 : y + 16 }}
    >
      <div className="flex items-center gap-2 border-b border-line px-2.5 py-1.5">
        <span
          className={cn(
            "h-[3px] w-4 shrink-0 rounded-full",
            cat === "weld" ? "bg-weld" : cat === "travel" ? "bg-travel" : "border-t border-dashed border-rapid bg-transparent",
          )}
        />
        <span className="font-mono text-xs font-semibold text-fg">L{m.line}</span>
        <span className="truncate font-mono text-xs text-muted">{text}</span>
      </div>
      <dl className="grid grid-cols-[64px_1fr] gap-x-2 gap-y-0.5 px-2.5 py-1.5 text-xs">
        {rows.map(([k, v]) => (
          <div key={k} className="contents">
            <dt className="text-muted">{k}</dt>
            <dd className="font-mono text-fg tnum">{v}</dd>
          </div>
        ))}
      </dl>
    </div>
  );
}

const STAGE_NAME: Record<string, string> = { config: "config", gcode: "G-code", plan: "plan", robot: "robot" };

function FailBanner({ program }: { program: ProgramView }) {
  if (isPlanning(program)) return <PlanningBanner />;
  if (program.ok) return null;
  const errors = program.diagnostics.filter((d) => d.severity === "error").length;
  const stage = program.stage_failed ?? "conversion";
  return (
    <button
      onClick={() => setTab("problems")}
      className="overlay pointer-events-auto flex items-center gap-2 !border-bad/50 px-3 py-1.5 text-sm hover:!bg-raised"
    >
      <OctagonX className="size-4 text-bad" />
      <span className="font-medium text-bad">Stopped at the {STAGE_NAME[stage] ?? stage} stage</span>
      <span className="text-muted">· {plural(errors, "error")} · export blocked</span>
    </button>
  );
}

function useSize(ref: React.RefObject<HTMLElement>) {
  const [size, setSize] = useState({ width: 0, height: 0 });
  useEffect(() => {
    const el = ref.current;
    if (!el) return;
    const ro = new ResizeObserver(([e]) => setSize({ width: e.contentRect.width, height: e.contentRect.height }));
    ro.observe(el);
    return () => ro.disconnect();
  }, [ref]);
  return size;
}

function View3D({ program, children, reserveLeft = 0 }: { program: ProgramView; children?: React.ReactNode; reserveLeft?: number }) {
  const ortho = useApp((s) => s.view.ortho);
  const root = useRef<HTMLDivElement>(null);
  const size = useSize(root);
  return (
    <div ref={root} className="relative h-full w-full overflow-hidden" style={{ background: "rgb(var(--vp-bg))" }}>
      <Canvas
        key={ortho ? "ortho" : "persp"}
        className="!absolute inset-0"
        orthographic={ortho}
        camera={
          ortho
            ? { up: [0, 0, 1], position: [-8000, -12000, 9000], zoom: 1, near: 0.1, far: 200000 }
            : { up: [0, 0, 1], position: [-400, -600, 450], fov: 35, near: 1, far: 60000 }
        }
        gl={{ antialias: true, alpha: true, preserveDrawingBuffer: true }}
        dpr={[1, 2]}
        frameloop="demand"
      >
        <Suspense fallback={null}>
          <Scene program={program} reserveLeft={reserveLeft} />
        </Suspense>
      </Canvas>
      {program.moves.length === 0 && program.robot?.status !== "preview" && (
        <div className="pointer-events-none absolute inset-0 flex items-center justify-center">
          <div className="overlay px-4 py-3 text-center text-sm text-muted">
            <MoveDiagonal className="mx-auto mb-1 size-5 text-faint" />
            No motion was parsed from {program.name}.
          </div>
        </div>
      )}
      {children}
      <HoverTip program={program} width={size.width} height={size.height} />
    </div>
  );
}

const layer = "pointer-events-none absolute z-10";

function SheetSelection({ program }: { program: ProgramView }) {
  const line = useApp((s) => s.selection.line);
  if (line == null) return null;
  return (
    <div className="overlay pointer-events-auto px-3 py-1.5">
      <SelectionInfo program={program} compact />
    </div>
  );
}

/**
 * One layout for both looks: full-bleed view, small floating controls, and the program
 * title block docked in the bottom-right corner like on a drawing.
 */
export function Viewport({ program }: { program: ProgramView }) {
  const showRobot = useApp((s) => s.view.showRobot);
  const robotOn = showRobot && program.robot?.status === "checked" && (program.robot?.samples.length ?? 0) > 0;
  return (
    <View3D program={program}>
      <div className={cn(layer, "inset-x-3 top-3 flex items-start justify-between gap-3")}>
        <ViewButtons />
        <Legend />
      </div>
      <div className={cn(layer, "inset-x-3 top-14 flex justify-center")}>
        <FailBanner program={program} />
      </div>
      <div className={cn(layer, "bottom-3 left-3 right-[396px] flex flex-col items-start gap-2")}>
        <SheetSelection program={program} />
        <LayerBar program={program} />
        {robotOn ? <PlaybackBar program={program} /> : showRobot && <RobotNotice program={program} />}
      </div>
      <div className={cn(layer, "bottom-0 right-0 flex flex-col items-end")}>
        <TitleBlock program={program} />
      </div>
    </View3D>
  );
}

/**
 * Start screen: the robot at HOME in its cell (SessionView.robot_preview) behind the drop zone,
 * which keeps `reserveLeft` px on the left. Switches to the program's view once one loads.
 */
export function PreviewView({ preview, reserveLeft }: { preview: RobotPreview; reserveLeft: number }) {
  const program = useMemo(() => previewProgram(preview), [preview]);
  const model = preview.model!;
  const q = preview.samples[0].joints;
  return (
    <View3D program={program} reserveLeft={reserveLeft}>
      <div className={cn(layer, "right-3 top-3 flex justify-end")}>
        <ViewButtons />
      </div>
      <div className={cn(layer, "bottom-3 right-3 flex justify-end")}>
        <div className="overlay pointer-events-auto flex items-center gap-2 px-3 py-1.5 text-xs" data-testid="robot-preview-caption">
          <span className="text-muted">At HOME</span>
          <span className="font-medium text-fg">{model.name}</span>
          <StatusBadge status={model.status} compact />
          <span className="font-mono text-2xs text-faint tnum">{q.map((v) => Math.round(v)).join(" / ")}°</span>
        </div>
      </div>
    </View3D>
  );
}
