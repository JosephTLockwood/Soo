import { Loader2, PlugZap, ShieldX } from "lucide-react";
import { useEffect, useRef, useState } from "react";
import { cameraPreset, dropFile, openProgram, saveConfig, select, setExportOpen, setView, useApp } from "@/store/app";
import type { SessionView } from "@/api/types";
import { ConfigSidebar } from "@/components/config/ConfigSidebar";
import { StartView } from "@/components/EmptyState";
import { ExportDialog } from "@/components/ExportDialog";
import { DropOverlay, PathPromptDialog, PlateChoiceDialog, Toasts, type DropTargets } from "@/components/Overlays";
import { LockLoader } from "@/components/LockLoader";
import { BottomPanel } from "@/components/panels/BottomPanel";
import { AppIcon, TopBar } from "@/components/TopBar";
import { APP_NAME } from "@/brand";
import { TooltipProvider } from "@/components/ui/tooltip";
import { setPlaybackIndex, setPlaying, usePlayback } from "@/store/playback";
import { Viewport } from "@/components/viewport/Viewport";

function isTyping(e: KeyboardEvent) {
  const t = e.target as HTMLElement | null;
  return !!t && (t.isContentEditable || ["INPUT", "TEXTAREA", "SELECT"].includes(t.tagName));
}

function useShortcuts() {
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      const mod = e.ctrlKey || e.metaKey;
      const k = e.key.toLowerCase();
      if (mod && k === "o") {
        e.preventDefault();
        void openProgram();
      } else if (mod && k === "s") {
        e.preventDefault();
        void saveConfig(e.shiftKey);
      } else if (mod && k === "e") {
        e.preventDefault();
        if (useApp.getState().session?.program) setExportOpen(true);
      } else if (!mod && !e.altKey && !isTyping(e) && !document.querySelector("[role=dialog]")) {
        if (k === "escape") select(null, "viewport");
        else if (k === "f") cameraPreset("fit");
        else if (k === "1") cameraPreset("iso");
        else if (k === "2") cameraPreset("top");
        else if (k === "3") cameraPreset("front");
        else if (k === "4") cameraPreset("cell");
        else if (k === "o") setView({ ortho: !useApp.getState().view.ortho });
        else if (k === "r") setView({ showRobot: !useApp.getState().view.showRobot });
        else if (e.key === " " && useApp.getState().view.showRobot && useApp.getState().session?.program?.robot?.samples.length) {
          e.preventDefault();
          const { playing, index } = usePlayback.getState();
          const n = useApp.getState().session!.program!.robot!.samples.length;
          if (!playing && index >= n - 1) setPlaybackIndex(0);
          setPlaying(!playing);
        }
      }
    };
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, []);
}

/** What a drop can do now: open (nothing loaded), replace (G-code loaded) or add/replace (parts on the plate). */
function dropTargets(session: SessionView | null): DropTargets {
  return session?.plate ? "add-replace" : session?.program ? "replace" : "open";
}

/** Window-wide drag and drop. With parts on the plate the overlay splits in two: dropping on the
 * left half adds the file to the plate, on the right half replaces what is loaded. */
function useFileDrop() {
  const [over, setOver] = useState(false);
  const [zone, setZone] = useState<"add" | "replace">("replace");
  const depth = useRef(0);
  useEffect(() => {
    const hasFiles = (e: DragEvent) => Array.from(e.dataTransfer?.types ?? []).includes("Files");
    const zoneAt = (e: DragEvent) =>
      dropTargets(useApp.getState().session) === "add-replace" && e.clientX < window.innerWidth / 2 ? "add" : "replace";
    const enter = (e: DragEvent) => {
      if (!hasFiles(e)) return;
      e.preventDefault();
      depth.current++;
      setOver(true);
    };
    const leave = (e: DragEvent) => {
      if (!hasFiles(e)) return;
      depth.current = Math.max(0, depth.current - 1);
      if (depth.current === 0) setOver(false);
    };
    const overFn = (e: DragEvent) => {
      if (!hasFiles(e)) return;
      e.preventDefault();
      if (e.dataTransfer) e.dataTransfer.dropEffect = "copy";
      setZone(zoneAt(e));
    };
    const drop = (e: DragEvent) => {
      if (!hasFiles(e)) return;
      e.preventDefault();
      depth.current = 0;
      setOver(false);
      const f = e.dataTransfer?.files?.[0];
      if (f) void dropFile(f, zoneAt(e));
    };
    window.addEventListener("dragenter", enter);
    window.addEventListener("dragleave", leave);
    window.addEventListener("dragover", overFn);
    window.addEventListener("drop", drop);
    return () => {
      window.removeEventListener("dragenter", enter);
      window.removeEventListener("dragleave", leave);
      window.removeEventListener("dragover", overFn);
      window.removeEventListener("drop", drop);
    };
  }, []);
  return { over, zone };
}

function BootScreen() {
  const boot = useApp((s) => s.boot);
  const err = useApp((s) => s.bootError);
  if (boot === "loading")
    return (
      <div className="flex h-full items-center justify-center">
        <div className="flex items-center gap-3 text-sm text-muted">
          <AppIcon size={28} />
          <Loader2 className="size-4 animate-spin" />
          Connecting to the converter…
        </div>
      </div>
    );
  const unauthorized = boot === "unauthorized";
  return (
    <div className="flex h-full items-center justify-center p-8">
      <div className="w-[480px] rounded-xl border border-line-strong bg-panel p-6 shadow-pop">
        <div className="mb-3 flex size-10 items-center justify-center rounded-lg border border-bad/40 bg-bad/10">
          {unauthorized ? <ShieldX className="size-5 text-bad" /> : <PlugZap className="size-5 text-bad" />}
        </div>
        <h1 className="text-base font-semibold text-fg">{unauthorized ? "Session token rejected" : `Can't reach the ${APP_NAME} back end`}</h1>
        <p className="mt-1 text-sm text-muted">
          {unauthorized
            ? "This window's token doesn't match the running back end. Close it and start ARC3D again."
            : "The converter service isn't answering on /api. Start it, then retry."}
        </p>
        {!unauthorized && (
          <pre className="mt-3 overflow-x-auto rounded-md border border-line bg-sunken px-3 py-2 font-mono text-xs text-fg">
            .venv\Scripts\python -m arc3d_krl.app --dev
          </pre>
        )}
        {err && <p className="mt-2 font-mono text-2xs text-faint">{err}</p>}
        <div className="mt-4 flex items-center gap-3">
          <button onClick={() => location.reload()} className="h-8 rounded-md bg-accent px-3 text-sm font-medium text-accent-fg hover:bg-accent/90">
            Retry
          </button>
          {!unauthorized && (
            <a href="?mock=1" className="text-sm text-accent hover:underline">
              Open with demo data instead
            </a>
          )}
        </div>
      </div>
    </div>
  );
}

export function App() {
  const boot = useApp((s) => s.boot);
  const program = useApp((s) => s.session?.program ?? null);
  const drop = useFileDrop();
  const targets = useApp((s) => dropTargets(s.session));
  const current = useApp((s) => s.session?.program?.name ?? null);
  useShortcuts();

  return (
    <TooltipProvider delayDuration={350} skipDelayDuration={150}>
      {boot !== "ready" ? (
        <BootScreen />
      ) : (
        <div className="flex h-full flex-col">
          <TopBar />
          <div className="flex min-h-0 flex-1">
            <ConfigSidebar />
            <main className="flex min-w-0 flex-1 flex-col">
              <div className="relative min-h-0 flex-1">{program ? <Viewport program={program} /> : <StartView />}</div>
              {program && <BottomPanel program={program} />}
            </main>
          </div>
        </div>
      )}
      <ExportDialog />
      <PathPromptDialog />
      <Toasts />
      <PlateChoiceDialog />
      <LockLoader />
      <DropOverlay active={drop.over} zone={drop.zone} targets={targets} current={current} />
    </TooltipProvider>
  );
}
