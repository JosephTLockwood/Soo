import { FileUp } from "lucide-react";
import { Fragment, useEffect, useState } from "react";
import { APP_NAME, APP_TAGLINE, PROJECT_NAME } from "@/brand";
import { samplePartGcode, sampleErrorGcode } from "@/mock/fixtures";
import { listExamples, loadExample, loadProgramText, openProgram, useApp } from "@/store/app";
import { useMarkers } from "@/components/panels/GcodePanel";
import { Button } from "@/components/ui/button";
import { Kbd } from "@/components/ui/kbd";
import { AppIcon } from "@/components/TopBar";

export function EmptyState() {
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
    <div className="flex h-full items-center justify-center p-8">
      <div className="flex w-full max-w-[520px] flex-col items-center text-center">
        <AppIcon size={44} />
        <div className="wordmark mt-3 text-lg text-fg">{APP_NAME}</div>
        <div className="mt-0.5 text-xs text-faint">
          {PROJECT_NAME} · {APP_TAGLINE}
        </div>

        <div className="mt-8 w-full rounded-lg border border-dashed border-line-strong px-8 py-9">
          <div className="text-base font-medium text-fg">Drop a G-code file here</div>
          <div className="mt-1 text-sm text-muted">NX toolpath output: .gcode, .nc or .txt</div>
          <div className="mt-5 flex items-center justify-center gap-3">
            <Button variant="primary" size="lg" onClick={() => void openProgram()}>
              <FileUp />
              {busy ?? "Open G-code…"}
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
