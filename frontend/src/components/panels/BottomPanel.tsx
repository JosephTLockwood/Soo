import * as Tabs from "@radix-ui/react-tabs";
import { useCallback, useRef, useState } from "react";
import type { ProgramView } from "@/api/types";
import { cn } from "@/lib/cn";
import { int } from "@/lib/format";
import { setTab, useApp, type Tab } from "@/store/app";
import { CountPill } from "@/components/ui/badges";
import { ChecksPanel, classifyCheck } from "./ChecksPanel";
import { GcodePanel } from "./GcodePanel";
import { JointsPanel } from "./JointsPanel";
import { KrlPanel } from "./KrlPanel";
import { ProblemsPanel } from "./ProblemsPanel";

function readHeight() {
  try {
    const v = Number(localStorage.getItem("arc3d.panelHeight"));
    return Number.isFinite(v) && v >= 140 ? v : 300;
  } catch {
    return 300;
  }
}

export function BottomPanel({ program }: { program: ProgramView }) {
  const tab = useApp((s) => s.tab);
  const config = useApp((s) => s.session!.config);
  const [height, setHeight] = useState(readHeight);
  const drag = useRef<{ y: number; h: number } | null>(null);

  const onDown = useCallback(
    (e: React.PointerEvent) => {
      drag.current = { y: e.clientY, h: height };
      (e.target as HTMLElement).setPointerCapture(e.pointerId);
    },
    [height],
  );
  const onMove = (e: React.PointerEvent) => {
    if (!drag.current) return;
    const max = Math.max(200, window.innerHeight - 260);
    setHeight(Math.min(max, Math.max(140, drag.current.h + drag.current.y - e.clientY)));
  };
  const onUp = () => {
    drag.current = null;
    try {
      localStorage.setItem("arc3d.panelHeight", String(height));
    } catch {
      /* ignore */
    }
  };

  const errors = program.diagnostics.filter((d) => d.severity === "error").length;
  const warnings = program.diagnostics.filter((d) => d.severity === "warning").length;
  const unchecked = Object.values(program.checks).filter((v) => classifyCheck(v) === "unchecked").length;

  const triggers: { id: Tab; label: string; extra: React.ReactNode }[] = [
    {
      id: "problems",
      label: "Problems",
      extra: (
        <span className="flex gap-1">
          {errors > 0 && <CountPill n={errors} tone="bad" />}
          {warnings > 0 && <CountPill n={warnings} tone="warn" />}
          {errors + warnings === 0 && <CountPill n={0} tone="muted" />}
        </span>
      ),
    },
    { id: "gcode", label: "G-code", extra: <span className="font-mono text-2xs text-faint tnum">{int(program.line_count)} lines</span> },
    {
      id: "krl",
      label: "KRL preview",
      extra: program.krl ? (
        <span className="text-2xs font-semibold text-warn">MOCK</span>
      ) : (
        <span className="text-2xs text-faint">none</span>
      ),
    },
    { id: "checks", label: "Checks & report", extra: unchecked > 0 ? <CountPill n={unchecked} tone="bad" /> : null },
    ...(program.robot?.status === "checked"
      ? [{ id: "joints" as Tab, label: "Joints", extra: program.robot.optimiser?.status === "optimised" ? <span className="text-2xs text-faint">optimised</span> : null }]
      : []),
  ];

  return (
    <Tabs.Root
      value={tab}
      onValueChange={(v) => setTab(v as Tab)}
      className="relative flex shrink-0 flex-col border-t border-line bg-panel"
      style={{ height }}
    >
      <div
        role="separator"
        aria-orientation="horizontal"
        aria-label="Resize panel"
        onPointerDown={onDown}
        onPointerMove={onMove}
        onPointerUp={onUp}
        className="absolute -top-[3px] left-0 right-0 z-10 h-[6px] cursor-row-resize transition-colors hover:bg-accent/40"
      />
      <Tabs.List className="flex h-9 shrink-0 items-stretch gap-1 border-b border-line px-2" aria-label="Program details">
        {triggers.map((t) => (
          <Tabs.Trigger
            key={t.id}
            value={t.id}
            className={cn(
              "relative inline-flex items-center gap-2 px-2.5 text-sm font-medium text-muted transition-colors hover:text-fg",
              "data-[state=active]:text-fg data-[state=active]:after:absolute data-[state=active]:after:inset-x-2 data-[state=active]:after:-bottom-px data-[state=active]:after:h-[2px] data-[state=active]:after:rounded-full data-[state=active]:after:bg-accent",
            )}
          >
            {t.label}
            {t.extra}
          </Tabs.Trigger>
        ))}
      </Tabs.List>
      <div className="min-h-0 flex-1">
        <Tabs.Content value="problems" className="h-full focus:outline-none">
          <ProblemsPanel program={program} />
        </Tabs.Content>
        <Tabs.Content value="gcode" className="h-full focus:outline-none">
          <GcodePanel program={program} />
        </Tabs.Content>
        <Tabs.Content value="krl" className="h-full focus:outline-none">
          <KrlPanel program={program} />
        </Tabs.Content>
        <Tabs.Content value="checks" className="h-full focus:outline-none">
          <ChecksPanel program={program} config={config} />
        </Tabs.Content>
        <Tabs.Content value="joints" className="h-full focus:outline-none">
          <JointsPanel program={program} />
        </Tabs.Content>
      </div>
    </Tabs.Root>
  );
}
