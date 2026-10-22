import { ArrowLeft, Bot, Box, Library, Loader2, Search, Trash2, TriangleAlert } from "lucide-react";
import { useEffect, useMemo, useState } from "react";
import type { ConfigSection, Diagnostic, RobotEntry, RobotSummary } from "@/api/types";
import { cn } from "@/lib/cn";
import {
  describeChange,
  editedFields,
  groupByFamily,
  robotNoteCaveat,
  robotSectionNote,
  robotSectionValues,
  searchRobots,
  sourceLine,
} from "@/lib/robotLibrary";
import { putSection, useApp } from "@/store/app";
import { removePack } from "@/store/packs";
import { robotEntry, useRobotEntry, useRobotList } from "@/store/robotLibrary";
import { Button } from "@/components/ui/button";
import { Dialog, DialogContent } from "@/components/ui/dialog";
import { Input } from "@/components/ui/controls";
import { SeverityIcon } from "@/components/ui/badges";
import { ImportNotice, ImportPackButton, ReasonList, usePackImport } from "./PackImport";

export function Tag({ children, tone = "muted", title }: { children: React.ReactNode; tone?: "muted" | "good" | "warn" | "accent"; title?: string }) {
  return (
    <span
      title={title}
      className={cn(
        "shrink-0 rounded px-1 py-px font-mono text-2xs",
        tone === "good" && "bg-good/15 text-good",
        tone === "warn" && "bg-warn/15 text-warn",
        tone === "accent" && "bg-accent/15 text-accent",
        tone === "muted" && "bg-hover text-muted",
      )}
    >
      {children}
    </span>
  );
}

/** The configured robot's library entry (if any) and where its values came from. */
export function useRobotSource(section: ConfigSection | undefined) {
  const { robots } = useRobotList();
  const values = section?.values ?? {};
  const id = typeof values.catalog_id === "string" ? values.catalog_id : null;
  const current = robots?.find((r) => r.id === id);
  const { entry } = useRobotEntry(id);
  const edited = entry && entry.id === id ? editedFields(entry, values) : [];
  return { current, edited, text: sourceLine(values, current, edited) };
}

/** Small "Choose from library…" link inside the Robot model section (the Robot group is the main entry). */
export function RobotLibraryBar({ section }: { section: ConfigSection }) {
  const [open, setOpen] = useState(false);
  return (
    <>
      <button onClick={() => setOpen(true)} className="inline-flex items-center gap-1 text-xs text-accent hover:underline">
        <Library className="size-3.5" />
        Choose from library…
      </button>
      <RobotPickerDialog open={open} onOpenChange={setOpen} section={section} />
    </>
  );
}

export function RobotPickerDialog({ open, onOpenChange, section }: { open: boolean; onOpenChange: (v: boolean) => void; section: ConfigSection }) {
  const api = useApp((s) => s.api);
  const { robots, error } = useRobotList();
  const [query, setQuery] = useState("");
  const [chosen, setChosen] = useState<RobotEntry | null>(null);
  const [loading, setLoading] = useState<string | null>(null);
  const [busy, setBusy] = useState(false);
  const [errors, setErrors] = useState<Diagnostic[]>([]);
  const [removing, setRemoving] = useState<{ id: string; error: string | null } | null>(null);
  const flow = usePackImport();

  useEffect(() => {
    if (open) {
      setQuery("");
      setChosen(null);
      setErrors([]);
      setRemoving(null);
      flow.clear();
    }
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [open]);

  const remove = async (id: string) => {
    const error = await removePack("robot", id);
    setRemoving(error ? { id, error } : null);
  };

  const groups = useMemo(() => groupByFamily(searchRobots(robots ?? [], query)), [robots, query]);
  const values = section.values ?? {};
  const next = chosen ? robotSectionValues(chosen, values) : null;

  const pick = async (r: RobotSummary) => {
    if (!api || loading) return;
    setLoading(r.id);
    setErrors([]);
    try {
      setChosen(await robotEntry(api, r.id));
    } catch (e) {
      setErrors([{ severity: "error", code: "LIBRARY", message: e instanceof Error ? e.message : String(e), line: null, text: null }]);
    } finally {
      setLoading(null);
    }
  };

  const apply = async () => {
    if (!chosen || !next || busy) return;
    setBusy(true);
    const r = await putSection("robot", { status: "mock", values: next, note: robotSectionNote(chosen), verified_by: null, verified_on: null });
    setBusy(false);
    if (r.ok) onOpenChange(false);
    else setErrors(r.diagnostics.length ? r.diagnostics : [{ severity: "error", code: "INVALID", message: r.detail ?? "rejected", line: null, text: null }]);
  };

  return (
    <Dialog open={open} onOpenChange={onOpenChange}>
      <DialogContent
        className="w-[600px]"
        icon={
          <div className="flex size-9 items-center justify-center rounded-lg border border-line bg-raised">
            <Bot className="size-5 text-muted" />
          </div>
        }
        title={chosen ? `Use ${chosen.name}?` : "Choose robot"}
        description={
          chosen
            ? "This replaces the robot's dimensions, joint limits and joint speeds. The section becomes Mock."
            : "KUKA's official robot descriptions (Apache-2.0), this cell's own robot and robots you imported as packs."
        }
        footer={
          chosen ? (
            <>
              <Button variant="ghost" onClick={() => setChosen(null)}>
                <ArrowLeft />
                Back
              </Button>
              <Button variant="primary" disabled={busy} onClick={() => void apply()}>
                {busy ? "Applying…" : "Replace robot values"}
              </Button>
            </>
          ) : (
            <>
              <ImportPackButton kind="robot" busy={flow.busy} onClick={flow.start} />
              <Button variant="ghost" onClick={() => onOpenChange(false)}>
                Cancel
              </Button>
            </>
          )
        }
      >
        {chosen && next ? (
          <div className="space-y-3.5">
            {section.status === "verified" && (
              <div className="flex gap-2 rounded-md border border-warn/40 bg-warn/10 px-3 py-2 text-sm">
                <TriangleAlert className="mt-0.5 size-4 shrink-0 text-warn" />
                <span>[robot] is Verified now. Choosing a library robot sets it back to Mock.</span>
              </div>
            )}
            <table className="w-full table-fixed text-xs">
              <thead>
                <tr className="text-left text-2xs uppercase tracking-wide text-faint">
                  <th className="w-[30%] pb-1 font-medium" />
                  <th className="pb-1 font-medium">Now</th>
                  <th className="pb-1 font-medium">After</th>
                </tr>
              </thead>
              <tbody>
                {describeChange(values, next).map((row) => (
                  <tr key={row.label} className="border-t border-line align-top">
                    <td className="py-1.5 pr-2 text-muted">{row.label}</td>
                    <td className="py-1.5 pr-2 font-mono text-faint tnum">{row.from}</td>
                    <td className="py-1.5 font-mono text-fg tnum">{row.to}</td>
                  </tr>
                ))}
              </tbody>
            </table>
            <div className="rounded-md border border-line bg-sunken px-3 py-2 text-xs leading-relaxed text-muted">
              <div>
                Source: <span className="text-fg">{chosen.source}</span>
              </div>
              {chosen.validation && (
                <div>
                  Conversion checked against the URDF at {chosen.validation.poses} poses: max {chosen.validation.max_position_error_mm} mm /{" "}
                  {chosen.validation.max_rotation_error_deg}°.
                </div>
              )}
              {chosen.pack && (
                <div>
                  Imported pack: made {chosen.pack.created} by {chosen.pack.created_by.tool}, imported {chosen.pack.installed_on || "?"}
                  {chosen.pack.file_name ? ` from ${chosen.pack.file_name}` : ""}.
                </div>
              )}
              <div className="mt-1 text-warn">{robotNoteCaveat(chosen)}</div>
            </div>
            {errors.length > 0 && <ErrorList errors={errors} />}
          </div>
        ) : (
          <div className="space-y-3">
            <div className="relative">
              <Search className="pointer-events-none absolute left-2 top-1/2 size-3.5 -translate-y-1/2 text-faint" />
              <Input
                autoFocus
                aria-label="Search robots"
                placeholder="Search: name, family, reach (e.g. arc, quantec, 1440)"
                value={query}
                onChange={(e) => setQuery(e.target.value)}
                className="pl-7"
              />
            </div>
            {error && <ErrorList errors={[{ severity: "error", code: "LIBRARY", message: `Robot library unavailable: ${error}`, line: null, text: null }]} />}
            {errors.length > 0 && <ErrorList errors={errors} />}
            <ImportNotice flow={flow} kind="robot" />
            {!robots && !error && (
              <div className="flex items-center gap-2 text-sm text-muted">
                <Loader2 className="size-4 animate-spin" /> Loading the library…
              </div>
            )}
            {robots && groups.length === 0 && <p className="text-sm text-muted">No robot matches “{query}”.</p>}
            <div className="max-h-[52vh] space-y-3 overflow-y-auto pr-1 scrollbar-thin" role="listbox" aria-label="Robots">
              {groups.map((g) => (
                <div key={g.family}>
                  <div className="sticky top-0 z-10 bg-panel pb-1 text-2xs font-semibold uppercase tracking-wide text-faint">{g.family}</div>
                  <div className="space-y-px">
                    {g.robots.map((r) =>
                      removing?.id === r.id ? (
                        <div key={r.id} className="space-y-1.5 rounded-md border border-bad/40 bg-bad/[0.06] px-2 py-1.5">
                          <div className="flex items-center gap-2">
                            <span className="min-w-0 flex-1 text-sm text-fg">
                              Remove <span className="font-medium">{r.name}</span> from your library?
                            </span>
                            <Button size="sm" variant="ghost" onClick={() => setRemoving(null)}>
                              Keep
                            </Button>
                            <Button size="sm" variant="danger" onClick={() => void remove(r.id)}>
                              Remove
                            </Button>
                          </div>
                          {removing.error && <ReasonList reasons={[removing.error]} />}
                        </div>
                      ) : (
                        <div key={r.id} className="group flex items-center gap-1">
                          <button
                            role="option"
                            aria-selected={r.id === values.catalog_id}
                            onClick={() => void pick(r)}
                            className={cn(
                              "flex min-w-0 flex-1 items-center gap-2 rounded-md px-2 py-1.5 text-left hover:bg-hover",
                              r.id === values.catalog_id && "bg-raised",
                            )}
                          >
                            <span className="min-w-0 flex-1 truncate text-sm text-fg">{r.name}</span>
                            {loading === r.id && <Loader2 className="size-3.5 animate-spin text-muted" />}
                            {r.id === values.catalog_id && <Tag>current</Tag>}
                            {r.arc && <Tag tone="accent">arc</Tag>}
                            {r.has_meshes && (
                              <Tag title="3D model available">
                                <Box className="mr-0.5 inline size-2.5" />
                                3D
                              </Tag>
                            )}
                            {r.custom ? (
                              <Tag tone="warn" title={`Imported pack · ${r.source}`}>
                                custom
                              </Tag>
                            ) : r.official ? (
                              <Tag tone="good" title="KUKA's official description (Apache-2.0)">
                                KUKA
                              </Tag>
                            ) : (
                              <Tag title={r.source}>cell</Tag>
                            )}
                            <span className="w-16 shrink-0 text-right font-mono text-xs text-muted tnum">{r.reach_mm != null ? `${r.reach_mm} mm` : "—"}</span>
                          </button>
                          {r.custom && (
                            <button
                              aria-label={`Remove ${r.name}`}
                              title="Remove this imported pack"
                              onClick={() => setRemoving({ id: r.id, error: null })}
                              className="rounded p-1.5 text-faint opacity-0 hover:bg-hover hover:text-bad focus-visible:opacity-100 group-hover:opacity-100"
                            >
                              <Trash2 className="size-3.5" />
                            </button>
                          )}
                        </div>
                      ),
                    )}
                  </div>
                </div>
              ))}
            </div>
          </div>
        )}
      </DialogContent>
    </Dialog>
  );
}

function ErrorList({ errors }: { errors: Diagnostic[] }) {
  return (
    <ul role="alert" className="space-y-1 rounded-md border border-bad/40 bg-bad/10 px-3 py-2">
      {errors.map((d, i) => (
        <li key={i} className="flex gap-2 text-sm text-fg">
          <SeverityIcon severity={d.severity} className="mt-0.5" />
          <span>{d.message}</span>
        </li>
      ))}
    </ul>
  );
}
