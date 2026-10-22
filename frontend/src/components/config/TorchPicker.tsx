import { ArrowLeft, Box, Flame, Loader2, Trash2, TriangleAlert } from "lucide-react";
import { useEffect, useState } from "react";
import type { ConfigSection, Diagnostic, TorchEntry } from "@/api/types";
import { cn } from "@/lib/cn";
import { describeTorchChange, tcpDiffers, tcpRequired, torchNote, torchToolValues } from "@/lib/packs";
import { putSection } from "@/store/app";
import { removePack } from "@/store/packs";
import { useTorchList } from "@/store/robotLibrary";
import { Button } from "@/components/ui/button";
import { Dialog, DialogContent } from "@/components/ui/dialog";
import { Switch } from "@/components/ui/controls";
import { ImportNotice, ImportPackButton, ReasonList, usePackImport } from "./PackImport";
import { Tag } from "./RobotPicker";

/** The configured torch's library entry, if [tool] names one. */
export function useTorchSource(section: ConfigSection | undefined) {
  const { torches } = useTorchList();
  const id = typeof section?.values?.torch_model === "string" ? section.values.torch_model : null;
  return { id, torch: torches?.find((t) => t.id === id) ?? null };
}

/** Small "Choose torch…" link inside the Tool (TCP) section. */
export function TorchLibraryBar({ section }: { section: ConfigSection }) {
  const [open, setOpen] = useState(false);
  const { torch, id } = useTorchSource(section);
  return (
    <>
      <div className="flex min-w-0 items-center gap-2 text-xs">
        <span className="min-w-0 flex-1 truncate text-muted" title={torch?.name ?? id ?? undefined}>
          Torch: <span className="text-fg">{torch?.name ?? id ?? "none (TCP line only)"}</span>
        </span>
        <button onClick={() => setOpen(true)} className="inline-flex shrink-0 items-center gap-1 text-accent hover:underline">
          <Flame className="size-3.5" />
          Choose torch…
        </button>
      </div>
      <TorchPickerDialog open={open} onOpenChange={setOpen} section={section} />
    </>
  );
}

/** The nominal TCP as [tool] takes it (KUKA $FLANGE). */
const frame = (t: TorchEntry) => {
  const f = t.tcp_kuka;
  return `${f.x}, ${f.y}, ${f.z} mm · ${f.a}/${f.b}/${f.c}°`;
};

export function TorchPickerDialog({ open, onOpenChange, section }: { open: boolean; onOpenChange: (v: boolean) => void; section: ConfigSection }) {
  const { torches, error } = useTorchList();
  const [chosen, setChosen] = useState<TorchEntry | null>(null);
  const [setTcp, setSetTcp] = useState(false);
  const [busy, setBusy] = useState(false);
  const [errors, setErrors] = useState<Diagnostic[]>([]);
  const [removing, setRemoving] = useState<{ id: string; error: string | null } | null>(null);
  const flow = usePackImport();
  const values = section.values ?? {};
  const mustSetTcp = tcpRequired(values);

  useEffect(() => {
    if (open) {
      setChosen(null);
      setErrors([]);
      setRemoving(null);
      flow.clear();
    }
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [open]);

  const pick = (t: TorchEntry) => {
    setChosen(t);
    setSetTcp(mustSetTcp);
    setErrors([]);
  };
  const next = chosen ? torchToolValues(chosen, values, setTcp) : null;

  const apply = async () => {
    if (!chosen || !next || busy) return;
    setBusy(true);
    const r = await putSection("tool", { status: "mock", values: next, note: torchNote(chosen, setTcp || mustSetTcp), verified_by: null, verified_on: null });
    setBusy(false);
    if (r.ok) onOpenChange(false);
    else setErrors(r.diagnostics.length ? r.diagnostics : [{ severity: "error", code: "INVALID", message: r.detail ?? "rejected", line: null, text: null }]);
  };

  const remove = async (id: string) => {
    const err = await removePack("torch", id);
    setRemoving(err ? { id, error: err } : null);
  };

  return (
    <Dialog open={open} onOpenChange={onOpenChange}>
      <DialogContent
        className="w-[600px]"
        icon={
          <div className="flex size-9 items-center justify-center rounded-lg border border-line bg-raised">
            <Flame className="size-5 text-muted" />
          </div>
        }
        title={chosen ? `Use ${chosen.name}?` : "Choose torch"}
        description={
          chosen
            ? "Sets the torch drawn at the flange and its collision capsules. The Tool (TCP) section becomes Mock."
            : "The cell's torch from its CAD, plus torches you imported as packs."
        }
        footer={
          chosen ? (
            <>
              <Button variant="ghost" onClick={() => setChosen(null)}>
                <ArrowLeft />
                Back
              </Button>
              <Button variant="primary" disabled={busy} onClick={() => void apply()}>
                {busy ? "Applying…" : "Use this torch"}
              </Button>
            </>
          ) : (
            <>
              <ImportPackButton kind="torch" busy={flow.busy} onClick={flow.start} />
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
                <span>[tool] is Verified now. Choosing a torch sets it back to Mock.</span>
              </div>
            )}
            <table className="w-full table-fixed text-xs">
              <thead>
                <tr className="text-left text-2xs uppercase tracking-wide text-faint">
                  <th className="w-[28%] pb-1 font-medium" />
                  <th className="pb-1 font-medium">Now</th>
                  <th className="pb-1 font-medium">After</th>
                </tr>
              </thead>
              <tbody>
                {describeTorchChange(values, next).map((row) => (
                  <tr key={row.label} className="border-t border-line align-top">
                    <td className="py-1.5 pr-2 text-muted">{row.label}</td>
                    <td className="break-words py-1.5 pr-2 font-mono text-faint tnum">{row.from}</td>
                    <td className={cn("break-words py-1.5 font-mono tnum", row.from === row.to ? "text-faint" : "text-fg")}>{row.to}</td>
                  </tr>
                ))}
              </tbody>
            </table>
            {tcpDiffers(values.frame, chosen) && (
              <div className="rounded-md border border-line bg-sunken px-3 py-2.5">
                <Switch
                  checked={setTcp || mustSetTcp}
                  disabled={mustSetTcp}
                  onCheckedChange={setSetTcp}
                  label={<span className="text-sm">Also set the TCP to this torch's nominal TCP</span>}
                />
                <p className="mt-1.5 pl-10 text-xs leading-relaxed text-muted">
                  <span className="font-mono tnum text-fg">{frame(chosen)}</span> in KUKA's $FLANGE frame, tool {chosen.torch_axis} along the
                  wire. <span className="text-warn">Nominal from CAD, not a measured TCP.</span>
                  {mustSetTcp && " Required: [tool] has no TCP yet, or one in the other flange convention."}
                </p>
              </div>
            )}
            <div className="rounded-md border border-line bg-sunken px-3 py-2 text-xs leading-relaxed text-muted">
              {chosen.capsule_method && <div>Capsules: {chosen.capsule_method}</div>}
              {chosen.mount && <div>Mount: {chosen.mount}</div>}
              {chosen.pack && (
                <div>
                  Imported pack: made {chosen.pack.created} by {chosen.pack.created_by.tool}, imported {chosen.pack.installed_on || "?"}.
                </div>
              )}
            </div>
            {errors.length > 0 && <ReasonList title="Not applied" reasons={errors.map((d) => d.message)} />}
          </div>
        ) : (
          <div className="space-y-3">
            {error && <ReasonList reasons={[`Torch library unavailable: ${error}`]} />}
            <ImportNotice flow={flow} kind="torch" />
            {!torches && !error && (
              <div className="flex items-center gap-2 text-sm text-muted">
                <Loader2 className="size-4 animate-spin" /> Loading torches…
              </div>
            )}
            <div className="space-y-px" role="listbox" aria-label="Torches">
              {torches?.map((t) =>
                removing?.id === t.id ? (
                  <div key={t.id} className="space-y-1.5 rounded-md border border-bad/40 bg-bad/[0.06] px-2 py-1.5">
                    <div className="flex items-center gap-2">
                      <span className="min-w-0 flex-1 text-sm text-fg">
                        Remove <span className="font-medium">{t.name}</span> from your library?
                      </span>
                      <Button size="sm" variant="ghost" onClick={() => setRemoving(null)}>
                        Keep
                      </Button>
                      <Button size="sm" variant="danger" onClick={() => void remove(t.id)}>
                        Remove
                      </Button>
                    </div>
                    {removing.error && <ReasonList reasons={[removing.error]} />}
                  </div>
                ) : (
                  <div key={t.id} className="group flex items-center gap-1">
                    <button
                      role="option"
                      aria-selected={t.id === values.torch_model}
                      onClick={() => pick(t)}
                      className={cn(
                        "flex min-w-0 flex-1 items-center gap-2 rounded-md px-2 py-1.5 text-left hover:bg-hover",
                        t.id === values.torch_model && "bg-raised",
                      )}
                    >
                      <span className="min-w-0 flex-1">
                        <span className="block truncate text-sm text-fg">{t.name}</span>
                        <span className="block truncate font-mono text-2xs text-faint tnum">
                          TCP {frame(t)} · {t.capsules.length} capsule{t.capsules.length === 1 ? "" : "s"}
                        </span>
                      </span>
                      {t.id === values.torch_model && <Tag>current</Tag>}
                      {t.mesh_url && (
                        <Tag title="3D model available">
                          <Box className="mr-0.5 inline size-2.5" />
                          3D
                        </Tag>
                      )}
                      {t.custom ? (
                        <Tag tone="warn" title="Imported pack">
                          custom
                        </Tag>
                      ) : (
                        <Tag title="From the cell CAD">cell</Tag>
                      )}
                    </button>
                    {t.custom && (
                      <button
                        aria-label={`Remove ${t.name}`}
                        title="Remove this imported pack"
                        onClick={() => setRemoving({ id: t.id, error: null })}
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
        )}
      </DialogContent>
    </Dialog>
  );
}
