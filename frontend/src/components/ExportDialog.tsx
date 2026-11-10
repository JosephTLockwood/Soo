import { CheckCircle2, Download, ExternalLink, FileText, FlaskConical, FolderOpen, Lock, OctagonX, ShieldAlert } from "lucide-react";
import { isPlanning, PlanningNote } from "@/components/PlanningProgress";
import { useEffect, useState } from "react";
import { ApiError } from "@/api/client";
import type { Diagnostic, ExportMode, ExportResult } from "@/api/types";
import { cn } from "@/lib/cn";
import { baseName } from "@/lib/format";
import { defaultModuleName, validateKrlName } from "@/lib/krlName";
import { nativeDialog, setExportOpen, setTab, toast, useApp } from "@/store/app";
import { Button } from "@/components/ui/button";
import { Dialog, DialogContent } from "@/components/ui/dialog";
import { Field, Input, Segmented } from "@/components/ui/controls";
import { SeverityIcon } from "@/components/ui/badges";

type Outcome =
  | { kind: "none" }
  | { kind: "written"; result: ExportResult }
  | { kind: "blocked"; reasons: string[]; detail: string }
  | { kind: "errors"; diagnostics: Diagnostic[]; detail: string }
  | { kind: "failed"; detail: string };

function readOutDir(): string {
  try {
    return localStorage.getItem("arc3d.outDir") ?? "";
  } catch {
    return "";
  }
}

export function ExportDialog() {
  const open = useApp((s) => s.exportOpen);
  const program = useApp((s) => s.session?.program);
  const config = useApp((s) => s.session?.config);
  const api = useApp((s) => s.api);
  const desktop = useApp((s) => s.desktop);
  const [mode, setMode] = useState<ExportMode>("mock");
  const [outDir, setOutDir] = useState(readOutDir);
  const [name, setName] = useState("");
  const [busy, setBusy] = useState(false);
  const [outcome, setOutcome] = useState<Outcome>({ kind: "none" });
  const [revealOk, setRevealOk] = useState(true);

  useEffect(() => {
    if (open) {
      setName(defaultModuleName(program?.name));
      setOutcome({ kind: "none" });
      setRevealOk(true);
    }
  }, [open, program?.name]);

  if (!program || !config) return null;
  const nameErr = validateKrlName(name);
  const errors = program.diagnostics.filter((d) => d.severity === "error").length;
  const planning = isPlanning(program);
  const blockedByErrors = !program.ok && !planning;
  const blockers = program.production_blockers;
  const canExport = !planning && !blockedByErrors && !nameErr && outDir.trim().length > 0 && !busy;

  const browse = async () => {
    try {
      const r = await nativeDialog("choose_folder");
      if (r && r !== "unsupported") setOutDir(r);
    } catch (e) {
      toast("error", "Folder dialog failed", e instanceof Error ? e.message : String(e));
    }
  };

  const run = async () => {
    if (!api || !canExport) return;
    setBusy(true);
    setOutcome({ kind: "none" });
    try {
      localStorage.setItem("arc3d.outDir", outDir.trim());
    } catch {
      /* ignore */
    }
    try {
      const result = await api.exportKrl({ mode, out_dir: outDir.trim(), name });
      setOutcome({ kind: "written", result });
    } catch (e) {
      if (e instanceof ApiError && e.status === 409) setOutcome({ kind: "blocked", reasons: e.reasons.length ? e.reasons : [e.detail], detail: e.detail });
      else if (e instanceof ApiError && e.status === 422) setOutcome({ kind: "errors", diagnostics: e.diagnostics, detail: e.detail });
      else setOutcome({ kind: "failed", detail: e instanceof Error ? e.message : String(e) });
    } finally {
      setBusy(false);
    }
  };

  const reveal = async (path: string) => {
    if (!api) return;
    try {
      await api.reveal(path);
    } catch (e) {
      if (e instanceof ApiError && e.status === 501) setRevealOk(false);
      else toast("error", "Could not open Explorer", e instanceof Error ? e.message : String(e));
    }
  };

  const written = outcome.kind === "written" ? outcome.result : null;

  return (
    <Dialog open={open} onOpenChange={setExportOpen}>
      <DialogContent
        className="w-[600px]"
        icon={
          <div className="flex size-9 items-center justify-center rounded-lg border border-line-strong bg-raised">
            <Download className="size-[18px] text-fg" />
          </div>
        }
        title="Export KRL"
        description={
          <>
            Writes <span className="font-mono text-xs">.src/.dat</span>, a conversion report and the config used. Output is always{" "}
            <span className="font-semibold text-warn">offline-generated, unverified KRL</span>.
          </>
        }
        footer={
          written ? (
            <>
              {desktop && revealOk && (
                <Button onClick={() => void reveal(written.out_dir)}>
                  <ExternalLink />
                  Show in Explorer
                </Button>
              )}
              <Button variant="primary" onClick={() => setExportOpen(false)}>
                Done
              </Button>
            </>
          ) : (
            <>
              <Button variant="ghost" onClick={() => setExportOpen(false)}>
                Cancel
              </Button>
              <Button variant={mode === "production" ? "secondary" : "primary"} disabled={!canExport} onClick={() => void run()}>
                {mode === "production" ? <Lock /> : <Download />}
                {busy ? "Exporting…" : mode === "production" ? "Try production export" : "Export mock / preview"}
              </Button>
            </>
          )
        }
      >
        {written ? (
          <div className="space-y-3">
            <div className="flex gap-2.5 rounded-md border border-good/30 bg-good/[0.08] px-3 py-2.5">
              <CheckCircle2 className="mt-0.5 size-4 shrink-0 text-good" />
              <div className="text-sm">
                <div className="font-medium text-fg">{written.files.length} files written</div>
                <div className="mt-0.5 break-all font-mono text-xs text-muted">{written.out_dir}</div>
              </div>
            </div>
            <div className="flex gap-2.5 rounded-md border border-warn/40 bg-warn/10 px-3 py-2 text-xs text-fg">
              <FlaskConical className="mt-px size-3.5 shrink-0 text-warn" />
              Not robot-ready. Check the KRL in simulation and on the controller; reachability and collisions are not checked.
            </div>
            <ul className="divide-y divide-line rounded-md border border-line bg-sunken">
              {written.files.map((f) => (
                <li key={f} className="flex items-center gap-2 px-3 py-1.5">
                  <FileText className="size-3.5 shrink-0 text-muted" />
                  <span className="truncate font-mono text-xs text-fg" title={f}>
                    {baseName(f)}
                  </span>
                </li>
              ))}
            </ul>
          </div>
        ) : (
          <div className="space-y-4">
            {planning && (
              <div className="rounded-md border border-line bg-raised px-3 py-2.5 text-sm">
                <PlanningNote what="export opens when the robot planning is done" />
              </div>
            )}
            {blockedByErrors && (
              <div className="flex items-start gap-2.5 rounded-md border border-bad/40 bg-bad/10 px-3 py-2.5">
                <OctagonX className="mt-0.5 size-4 shrink-0 text-bad" />
                <div className="text-sm">
                  <div className="font-medium text-fg">Export is disabled: the program has {errors} error{errors === 1 ? "" : "s"}</div>
                  <div className="text-muted">
                    Conversion stopped at the {program.stage_failed ?? "?"} stage. Nothing can be exported until it passes.{" "}
                    <button
                      className="font-medium text-accent hover:underline"
                      onClick={() => {
                        setTab("problems");
                        setExportOpen(false);
                      }}
                    >
                      Show problems
                    </button>
                  </div>
                </div>
              </div>
            )}
            <Field label="Mode">
              <Segmented
                ariaLabel="Export mode"
                value={mode}
                onChange={(m) => {
                  setMode(m);
                  setOutcome({ kind: "none" });
                }}
                className="w-full"
                options={[
                  { value: "mock", label: <><FlaskConical className="text-warn" /> Mock / preview</> },
                  {
                    value: "production",
                    label: (
                      <>
                        <Lock className={blockers.length ? "text-bad" : undefined} /> Production
                        {blockers.length > 0 && <span className="text-2xs text-bad">blocked</span>}
                      </>
                    ),
                  },
                ]}
              />
            </Field>
            {mode === "mock" ? (
              <p className="-mt-1.5 text-xs text-muted">
                Uses mock example values where the config has them. Every file is labelled MOCK / PREVIEW and starts with a HALT.
              </p>
            ) : outcome.kind === "blocked" ? null : (
              <div className="-mt-1 rounded-md border border-bad/35 bg-bad/[0.07]">
                <div className="flex items-center gap-2 border-b border-bad/25 px-3 py-2 text-sm font-medium text-fg">
                  <ShieldAlert className="size-4 text-bad" />
                  {blockers.length ? `${blockers.length} production blockers` : "No blockers reported by the back end"}
                </div>
                {blockers.length > 0 && (
                  <ol className="max-h-[168px] space-y-0.5 overflow-y-auto px-3 py-2 scrollbar-thin">
                    {blockers.map((b, i) => (
                      <li key={i} className="flex gap-2 text-xs text-fg">
                        <span className="w-4 shrink-0 text-right font-mono text-faint">{i + 1}</span>
                        {b}
                      </li>
                    ))}
                  </ol>
                )}
                <p className="border-t border-bad/25 px-3 py-1.5 text-2xs text-muted">
                  The back end decides. A blocked request is refused (409) and nothing is written.
                </p>
              </div>
            )}
            <Field label="Output folder" htmlFor="ex-dir" hint={!desktop ? "Browser mode: type a folder path on the computer running the back end" : undefined}>
              <div className="flex gap-2">
                <Input id="ex-dir" value={outDir} onChange={(e) => setOutDir(e.target.value)} placeholder="C:\ARC3D\out" className="font-mono" spellCheck={false} />
                {desktop && (
                  <Button onClick={() => void browse()}>
                    <FolderOpen />
                    Browse…
                  </Button>
                )}
              </div>
            </Field>
            <Field label="Module name" htmlFor="ex-name" unit={`${name.length}/24`} error={nameErr}>
              <Input
                id="ex-name"
                value={name}
                onChange={(e) => setName(e.target.value)}
                invalid={!!nameErr}
                className="font-mono"
                spellCheck={false}
                maxLength={40}
              />
            </Field>
            {outcome.kind === "blocked" && (
              <div role="alert" className="rounded-md border border-bad/50 bg-bad/10 px-3 py-2.5">
                <div className="flex items-center gap-2 text-sm font-semibold text-bad">
                  <Lock className="size-4" /> Refused: production export is blocked
                </div>
                <ul className="mt-1.5 list-disc space-y-0.5 pl-5 text-xs text-fg">
                  {outcome.reasons.map((r, i) => (
                    <li key={i}>{r}</li>
                  ))}
                </ul>
                <div className="mt-1.5 text-2xs text-muted">The back end refused the request (409). Nothing was written.</div>
              </div>
            )}
            {outcome.kind === "errors" && (
              <div role="alert" className="rounded-md border border-bad/50 bg-bad/10 px-3 py-2.5">
                <div className="text-sm font-semibold text-bad">Refused: {outcome.detail}</div>
                <ul className="mt-1.5 space-y-1">
                  {outcome.diagnostics.slice(0, 8).map((d, i) => (
                    <li key={i} className="flex gap-2 text-xs text-fg">
                      <SeverityIcon severity={d.severity} className="mt-px size-3" />
                      <span>
                        {d.line != null && <span className="font-mono text-muted">L{d.line} </span>}
                        {d.message}
                      </span>
                    </li>
                  ))}
                </ul>
              </div>
            )}
            {outcome.kind === "failed" && (
              <div role="alert" className={cn("rounded-md border border-bad/50 bg-bad/10 px-3 py-2 text-sm text-fg")}>
                Export failed: {outcome.detail}
              </div>
            )}
          </div>
        )}
      </DialogContent>
    </Dialog>
  );
}
