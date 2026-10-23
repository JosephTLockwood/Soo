import { FileUp } from "lucide-react";
import { Fragment, useEffect, useState } from "react";
import { APP_NAME, APP_TAGLINE, PROJECT_NAME } from "@/brand";
import { samplePartGcode, sampleErrorGcode } from "@/mock/fixtures";
import { listExamples, loadExample, loadProgramText, openProgram, useApp } from "@/store/app";
import { useMarkers } from "@/components/panels/GcodePanel";
import { Button } from "@/components/ui/button";
import { Kbd } from "@/components/ui/kbd";
import { AppIcon } from "@/components/TopBar";
import { PreviewView } from "@/components/viewport/Viewport";
import { cn } from "@/lib/cn";
import { hasPreview } from "@/lib/preview";

/** Space the floating drop zone keeps on the left of the 3D start view (px). */
const START_PANEL_W = 500;

/**
 * No program yet: the robot at HOME in its cell (SessionView.robot_preview) fills the view and
 * the drop zone floats on the left; without a preview, the drop zone alone.
 */
export function StartView() {
  const preview = useApp((s) => s.session?.robot_preview);
  if (!hasPreview(preview)) return <EmptyState />;
  return (
    <div className="relative h-full w-full">
      <PreviewView preview={preview} reserveLeft={START_PANEL_W} />
      <EmptyState floating />
    </div>
  );
}

export function EmptyState({ floating = false }: { floating?: boolean }) {
  const markers = useMarkers();
  const busy = useApp((s) => s.busy);
  const mock = useApp((s) => s.mock);
  // The back end ships example programs that match its config; mock mode uses built-in fixtures.
  const [examples, setExamples] = useState<{ name: string; title: string }[]>([]);
  useEffect(() => {
    if (mock) return;
    void listExamples().then(setExamples);
  }, [mock]);
  return (
    <div
      className={
        floating
          ? "pointer-events-none absolute inset-y-0 left-0 z-20 flex items-center p-5"
          : "flex h-full items-center justify-center p-8"
      }
      style={floating ? { width: START_PANEL_W } : undefined}
    >
      <div
        className={cn(
          "flex w-full max-w-[520px] flex-col items-center text-center",
          floating && "pointer-events-auto max-h-full overflow-y-auto rounded-xl border border-line bg-panel/90 px-6 py-7 shadow-pop backdrop-blur-sm scrollbar-thin",
        )}
      >
        <AppIcon size={44} />
        <div className="wordmark mt-3 text-lg text-fg">{APP_NAME}</div>
        <div className="mt-0.5 text-xs text-faint">
          {PROJECT_NAME} · {APP_TAGLINE}
        </div>

        <div className="mt-8 w-full rounded-lg border border-dashed border-line-strong px-8 py-9">
          <div className="text-base font-medium text-fg">Drop G-code or a part here</div>
          <div className="mt-1 text-sm text-muted">NX toolpath output (.gcode, .nc, .txt), or a STEP / STL part that Soo slices into layers</div>
          <div className="mt-5 flex items-center justify-center gap-3">
            <Button variant="primary" size="lg" onClick={() => void openProgram()}>
              <FileUp />
              {busy ?? "Open file…"}
            </Button>
            <span className="flex items-center gap-1 text-xs text-faint">
              <Kbd>Ctrl</Kbd>
              <Kbd>O</Kbd>
            </span>
          </div>
        </div>

        <div className="mt-4 flex flex-wrap items-center justify-center gap-1 text-xs text-muted">
          <span className="mr-1">Examples:</span>
          {mock ? (
            <>
              <Button size="sm" variant="ghost" onClick={() => void loadProgramText("sample_wall.gcode", samplePartGcode())}>
                Wall, 16 layers
              </Button>
              <span className="text-faint">·</span>
              <Button size="sm" variant="ghost" onClick={() => void loadProgramText("sample_with_errors.gcode", sampleErrorGcode())}>
                File with errors
              </Button>
            </>
          ) : (
            examples.map((ex, i) => (
              <Fragment key={ex.name}>
                {i > 0 && <span className="text-faint">·</span>}
                <Button size="sm" variant="ghost" onClick={() => void loadExample(ex.name)}>
                  {ex.title}
                </Button>
              </Fragment>
            ))
          )}
        </div>

        <p className="mt-8 max-w-[420px] text-xs leading-relaxed text-faint">
          Deposition starts and stops only at the configured markers
          {markers.on && markers.off ? (
            <>
              {" "}
              (<span className="font-mono">{markers.on}</span> / <span className="font-mono">{markers.off}</span>)
            </>
          ) : null}
          . Nothing is inferred from G1, E or spindle words; unknown commands are errors. Output is always offline-generated, unverified KRL.
        </p>
      </div>
    </div>
  );
}
