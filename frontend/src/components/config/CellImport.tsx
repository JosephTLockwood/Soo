import { Boxes, Loader2, PackagePlus, TriangleAlert } from "lucide-react";
import { useState } from "react";
import type { ConfigSection, PackImportResult } from "@/api/types";
import { cn } from "@/lib/cn";
import { cellDiffRows, cellDiffSummary, type DiffKind } from "@/lib/packs";
import { requestSession, toast, useApp } from "@/store/app";
import { importPack, type ImportOutcome } from "@/store/packs";
import { Button } from "@/components/ui/button";
import { Dialog, DialogContent } from "@/components/ui/dialog";
import { ReasonList } from "./PackImport";

const KIND: Record<DiffKind, { label: string; cls: string; sign: string }> = {
  changed: { label: "Changed", cls: "bg-warn/15 text-warn", sign: "~" },
  added: { label: "Added", cls: "bg-good/15 text-good", sign: "+" },
  removed: { label: "Removed", cls: "bg-bad/15 text-bad", sign: "−" },
  unchanged: { label: "Same", cls: "bg-hover text-muted", sign: "=" },
};

/** "Import cell…" inside the Cell geometry section: a cell pack, its diff, then Apply or Cancel. */
export function CellImportBar({ section }: { section: ConfigSection }) {
  const [outcome, setOutcome] = useState<ImportOutcome | null>(null);
  const [busy, setBusy] = useState(false);
  const run = async (step: () => Promise<ImportOutcome>) => {
    setBusy(true);
    const o = await step();
    setBusy(false);
    setOutcome(o.state === "cancelled" ? null : o);
  };
  const pack = typeof section.values?.pack_id === "string" ? section.values.pack_id : null;
  return (
    <>
      <div className="flex min-w-0 items-center gap-2 text-xs">
        <span className="min-w-0 flex-1 truncate text-muted">
          {pack ? (
            <>
              From cell pack <span className="font-mono text-fg">{pack}</span>
            </>
          ) : (
            "Boxes entered by hand"
          )}
        </span>
        <button
          onClick={() => void run(importPack)}
          disabled={busy}
          className="inline-flex shrink-0 items-center gap-1 text-accent hover:underline disabled:opacity-50"
        >
          {busy ? <Loader2 className="size-3.5 animate-spin" /> : <PackagePlus className="size-3.5" />}
          Import cell…
        </button>
      </div>
      <CellDiffDialog
        outcome={outcome}
        section={section}
        busy={busy}
        onReplace={() => outcome?.state === "exists" && void run(outcome.replace)}
        onClose={() => setOutcome(null)}
      />
    </>
  );
}

export function CellDiffDialog({
  outcome,
  section,
  busy,
  onReplace,
  onClose,
}: {
  outcome: ImportOutcome | null;
  section: ConfigSection;
  busy: boolean;
  onReplace: () => void;
  onClose: () => void;
}) {
  const api = useApp((s) => s.api);
  const [applying, setApplying] = useState(false);
  const [error, setError] = useState<string | null>(null);
  const open = !!outcome && outcome.state !== "cancelled";
  const result: PackImportResult | null = outcome?.state === "done" ? outcome.result : null;
  const isCell = result?.kind === "cell" && !!result.diff;

  const apply = async () => {
    if (!api || !result) return;
    setApplying(true);
    setError(null);
    try {
      await requestSession(() => api.applyCellPack(result.id));
      toast("success", "Cell boxes applied", `[cell] from ${result.pack.name} (Mock)`);
      onClose();
    } catch (e) {
      setError(e instanceof Error ? e.message : String(e));
    } finally {
      setApplying(false);
    }
  };

  const rows = isCell ? cellDiffRows(result!.diff!) : [];
  const title =
    outcome?.state === "invalid"
      ? "Cell pack rejected"
      : outcome?.state === "exists"
        ? "Replace the imported pack?"
        : isCell
          ? `Apply ${result!.pack.name}?`
          : "Not a cell pack";

  return (
    <Dialog open={open} onOpenChange={(v) => !v && onClose()}>
      <DialogContent
        className="w-[680px]"
        icon={
          <div className="flex size-9 items-center justify-center rounded-lg border border-line bg-raised">
            <Boxes className="size-5 text-muted" />
          </div>
        }
        title={title}
        description={
          isCell
            ? `${cellDiffSummary(result!.diff!)}. Boxes in robot base (ROBROOT) mm. Nothing changes until you apply.`
            : undefined
        }
        footer={
          outcome?.state === "exists" ? (
            <>
              <Button variant="ghost" onClick={onClose}>
                Cancel
              </Button>
              <Button variant="primary" disabled={busy} onClick={onReplace}>
                {busy ? "Importing…" : "Replace and show the diff"}
              </Button>
            </>
          ) : isCell ? (
            <>
              <Button variant="ghost" onClick={onClose}>
                Cancel
              </Button>
              <Button variant="primary" disabled={applying} onClick={() => void apply()}>
                {applying ? "Applying…" : "Apply to [cell]"}
              </Button>
            </>
          ) : (
            <Button variant="ghost" onClick={onClose}>
              Close
            </Button>
          )
        }
      >
        {outcome?.state === "invalid" && <ReasonList title={`${outcome.reasons.length} problem${outcome.reasons.length === 1 ? "" : "s"}`} reasons={outcome.reasons} />}
        {outcome?.state === "exists" && (
          <p className="text-sm text-fg">
            A cell pack with id <span className="font-mono text-xs">{outcome.existing.id}</span> is already imported ({outcome.existing.name}, made{" "}
            {outcome.existing.created}). Replace it with <span className="font-medium">{outcome.incoming.name}</span> (made {outcome.incoming.created})?
          </p>
        )}
        {result && !isCell && (
          <p className="text-sm text-fg">
            Imported {result.pack.name}, a {result.kind} pack. Choose it from the {result.kind} picker; only cell packs change [cell].
          </p>
        )}
        {isCell && (
          <div className="space-y-3">
            {section.status === "verified" && (
              <div className="flex gap-2 rounded-md border border-warn/40 bg-warn/10 px-3 py-2 text-sm">
                <TriangleAlert className="mt-0.5 size-4 shrink-0 text-warn" />
                <span>[cell] is Verified now. Applying sets it back to Mock.</span>
              </div>
            )}
            <table className="w-full table-fixed text-xs" aria-label="Cell box changes">
              <thead>
                <tr className="text-left text-2xs uppercase tracking-wide text-faint">
                  <th className="w-[70px] pb-1 font-medium" />
                  <th className="w-[26%] pb-1 font-medium">Box</th>
                  <th className="pb-1 font-medium">Min → max (mm)</th>
                </tr>
              </thead>
              <tbody>
                {rows.map((r, i) => (
                  <tr key={i} className={cn("border-t border-line align-top", r.kind === "unchanged" && "text-faint")}>
                    <td className="py-1.5 pr-2">
                      <span className={cn("inline-flex h-5 items-center gap-1 rounded px-1.5 text-2xs font-semibold uppercase tracking-wide", KIND[r.kind].cls)}>
                        {KIND[r.kind].label}
                      </span>
                    </td>
                    <td className={cn("break-words py-1.5 pr-2", r.kind === "removed" ? "text-muted line-through" : r.kind !== "unchanged" && "text-fg")}>
                      {r.name}
                    </td>
                    <td className="py-1.5 font-mono tnum">
                      {r.kind === "changed" ? (
                        <>
                          <div className="text-faint line-through">{r.from}</div>
                          <div className="text-fg">{r.to}</div>
                          <div className="mt-0.5 text-warn">{r.delta.join(" · ")}</div>
                        </>
                      ) : (
                        <span className={r.kind === "added" ? "text-fg" : undefined}>{r.to ?? r.from}</span>
                      )}
                    </td>
                  </tr>
                ))}
              </tbody>
            </table>
            <div className="rounded-md border border-line bg-sunken px-3 py-2 text-xs leading-relaxed text-muted">
              <div>
                Source: <span className="text-fg">{result!.pack.source}</span>
              </div>
              <div>
                Made {result!.pack.created} by {result!.pack.created_by.tool}
                {result!.pack.has_mesh ? "; has a display mesh (drawn translucent in the 3D view)" : ""}.
              </div>
              <div className="mt-1 text-warn">Applying sets [cell] to Mock with a note naming this pack. Check every box against the real cell.</div>
            </div>
            {error && <ReasonList title="Not applied" reasons={[error]} />}
          </div>
        )}
      </DialogContent>
    </Dialog>
  );
}
