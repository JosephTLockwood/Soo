import { CircleCheck, PackagePlus, TriangleAlert } from "lucide-react";
import { useState } from "react";
import type { PackKind } from "@/api/types";
import { importPack, type ImportOutcome } from "@/store/packs";
import { Button } from "@/components/ui/button";
import { SeverityIcon } from "@/components/ui/badges";

/** Reasons from the back end (a rejected pack, a refused removal) as a readable list. */
export function ReasonList({ title, reasons }: { title?: string; reasons: string[] }) {
  return (
    <div role="alert" className="rounded-md border border-bad/40 bg-bad/10 px-3 py-2">
      {title && <div className="mb-1 text-2xs font-semibold uppercase tracking-wide text-bad">{title}</div>}
      <ul className="space-y-1">
        {reasons.map((r, i) => (
          <li key={i} className="flex gap-2 text-sm text-fg">
            <SeverityIcon severity="error" className="mt-0.5" />
            <span className="min-w-0 break-words">{r}</span>
          </li>
        ))}
      </ul>
    </div>
  );
}

/** The import flow's state for a picker: start(), and the outcome to show. */
export function usePackImport(onDone?: (o: Extract<ImportOutcome, { state: "done" }>) => void) {
  const [outcome, setOutcome] = useState<ImportOutcome | null>(null);
  const [busy, setBusy] = useState(false);
  const run = async (step: () => Promise<ImportOutcome>) => {
    setBusy(true);
    const o = await step();
    setBusy(false);
    setOutcome(o.state === "cancelled" ? null : o);
    if (o.state === "done") onDone?.(o);
  };
  return {
    outcome,
    busy,
    start: () => void run(importPack),
    replace: () => outcome?.state === "exists" && void run(outcome.replace),
    clear: () => setOutcome(null),
  };
}

export function ImportPackButton({ kind, busy, onClick }: { kind: PackKind; busy: boolean; onClick: () => void }) {
  return (
    <Button variant="secondary" onClick={onClick} disabled={busy} className="mr-auto">
      <PackagePlus />
      {busy ? "Importing…" : `Import ${kind} pack…`}
    </Button>
  );
}

/** What happened to the last import: done, needs a replace confirmation, or rejected with reasons. */
export function ImportNotice({ flow, kind }: { flow: ReturnType<typeof usePackImport>; kind: PackKind }) {
  const o = flow.outcome;
  if (!o || o.state === "cancelled") return null;
  if (o.state === "invalid") return <ReasonList title={`${o.detail}: ${o.reasons.length} problem${o.reasons.length === 1 ? "" : "s"}`} reasons={o.reasons} />;
  if (o.state === "exists")
    return (
      <div role="alert" className="space-y-2 rounded-md border border-warn/40 bg-warn/10 px-3 py-2 text-sm">
        <div className="flex gap-2">
          <TriangleAlert className="mt-0.5 size-4 shrink-0 text-warn" />
          <div className="min-w-0">
            <div className="text-fg">
              A {o.existing.kind} pack with id <span className="font-mono text-xs">{o.existing.id}</span> is already imported.
            </div>
            <div className="mt-0.5 text-xs text-muted">
              Now: {o.existing.name} (made {o.existing.created}, imported {o.existing.installed_on || "?"}). New: {o.incoming.name} (made{" "}
              {o.incoming.created}).
            </div>
          </div>
        </div>
        <div className="flex justify-end gap-2">
          <Button size="sm" variant="ghost" onClick={flow.clear}>
            Keep the current one
          </Button>
          <Button size="sm" variant="primary" disabled={flow.busy} onClick={flow.replace}>
            Replace it
          </Button>
        </div>
      </div>
    );
  const r = o.result;
  const other = r.kind !== kind;
  return (
    <div role="status" className="flex gap-2 rounded-md border border-good/30 bg-good/[0.08] px-3 py-2 text-sm">
      <CircleCheck className="mt-0.5 size-4 shrink-0 text-good" />
      <span className="min-w-0 text-fg">
        {r.status === "unchanged" ? "Already imported" : r.status === "replaced" ? "Replaced" : "Imported"} {r.pack.name}
        <span className="text-muted"> ({r.kind} pack)</span>
        {other && <span className="text-muted">. It is not a {kind}: choose it from the {r.kind === "cell" ? "Cell geometry section" : `${r.kind} picker`}.</span>}
      </span>
    </div>
  );
}
