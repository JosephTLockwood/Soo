import { FlaskConical, ShieldCheck } from "lucide-react";
import { useEffect, useState } from "react";
import type { ConfigSection, Diagnostic } from "@/api/types";
import { todayIso } from "@/lib/format";
import { Button } from "@/components/ui/button";
import { Dialog, DialogContent } from "@/components/ui/dialog";
import { Field, Input } from "@/components/ui/controls";
import { SeverityIcon } from "@/components/ui/badges";
import type { SummaryRow } from "./editors";

export const CONFIRM_PHRASE = "Confirmed by measurement on the real cell";

export function phraseMatches(s: string): boolean {
  return s.trim().replace(/\s+/g, " ").replace(/\.$/, "").toLowerCase() === CONFIRM_PHRASE.toLowerCase();
}

function ValueSummary({ rows }: { rows: SummaryRow[] }) {
  if (!rows.length) return <p className="text-sm text-muted">This section has no values.</p>;
  return (
    <dl className="grid max-h-[220px] grid-cols-2 gap-x-4 gap-y-1 overflow-y-auto rounded-md border border-line bg-sunken px-3 py-2 scrollbar-thin">
      {rows.map((r, i) => (
        <div key={`${r.label}-${i}`} className="flex min-w-0 items-baseline justify-between gap-2 text-xs">
          <dt className="truncate text-muted">{r.label}</dt>
          <dd className="truncate font-mono text-fg tnum">
            {r.value}
            {r.unit && r.value !== "—" && <span className="ml-1 text-faint">{r.unit}</span>}
          </dd>
        </div>
      ))}
    </dl>
  );
}

export function VerifyDialog({
  open,
  onOpenChange,
  section,
  rows,
  onConfirm,
}: {
  open: boolean;
  onOpenChange: (v: boolean) => void;
  section: ConfigSection;
  rows: SummaryRow[];
  onConfirm: (by: string, on: string) => Promise<Diagnostic[] | null>;
}) {
  const [by, setBy] = useState("");
  const [on, setOn] = useState(todayIso());
  const [phrase, setPhrase] = useState("");
  const [busy, setBusy] = useState(false);
  const [errors, setErrors] = useState<Diagnostic[]>([]);

  useEffect(() => {
    if (open) {
      setBy(section.verified_by ?? "");
      setOn(todayIso());
      setPhrase("");
      setErrors([]);
    }
  }, [open, section.verified_by]);

  const dateOk = /^\d{4}-\d{2}-\d{2}$/.test(on) && on <= todayIso();
  const ok = by.trim().length >= 2 && dateOk && phraseMatches(phrase);
  const fromMock = section.status === "mock";

  const submit = async () => {
    if (!ok || busy) return;
    setBusy(true);
    const errs = await onConfirm(by.trim(), on);
    setBusy(false);
    if (errs) setErrors(errs);
    else onOpenChange(false);
  };

  return (
    <Dialog open={open} onOpenChange={onOpenChange}>
      <DialogContent
        className="w-[560px]"
        icon={
          <div className="flex size-9 items-center justify-center rounded-lg border border-good/30 bg-good/10">
            <ShieldCheck className="size-5 text-good" />
          </div>
        }
        title={`Mark [${section.name}] as verified`}
        description="Verified values are treated as measured on the real cell. Production export relies on them."
        footer={
          <>
            <Button variant="ghost" onClick={() => onOpenChange(false)}>
              Cancel
            </Button>
            <Button variant="primary" disabled={!ok || busy} onClick={submit} className="bg-good text-white hover:bg-good/90">
              <ShieldCheck />
              {busy ? "Saving…" : "Mark verified"}
            </Button>
          </>
        }
      >
        <form
          className="space-y-4"
          onSubmit={(e) => {
            e.preventDefault();
            void submit();
          }}
        >
          {fromMock && (
            <div className="flex gap-2.5 rounded-md border border-warn/40 bg-warn/10 px-3 py-2.5 text-sm">
              <FlaskConical className="mt-0.5 size-4 shrink-0 text-warn" />
              <div>
                <div className="font-semibold text-warn">These are MOCK example values</div>
                <div className="text-fg/90">
                  Only verify if you measured <em>these exact numbers</em> on the real cell. Otherwise enter the measured values first.
                </div>
              </div>
            </div>
          )}
          <div>
            <div className="mb-1.5 text-xs font-medium text-muted">Values you are verifying</div>
            <ValueSummary rows={rows} />
          </div>
          <div className="grid grid-cols-[1fr_150px] gap-3">
            <Field label="Verified by" htmlFor="vf-by">
              <Input id="vf-by" autoFocus value={by} onChange={(e) => setBy(e.target.value.replace(/[\u0000-\u001f\u007f-\u009f\u2028\u2029]+/g, " "))} placeholder="Name of the person who measured" />
            </Field>
            <Field label="Date" htmlFor="vf-on" error={on && !dateOk ? "Not a past date" : null}>
              <Input id="vf-on" type="date" value={on} max={todayIso()} onChange={(e) => setOn(e.target.value)} className="font-mono" />
            </Field>
          </div>
          <Field
            label={
              <span>
                Type <span className="font-mono text-fg">“{CONFIRM_PHRASE}”</span> to confirm
              </span>
            }
            htmlFor="vf-phrase"
          >
            <Input
              id="vf-phrase"
              value={phrase}
              onChange={(e) => setPhrase(e.target.value)}
              placeholder={CONFIRM_PHRASE}
              autoComplete="off"
              spellCheck={false}
              className={phraseMatches(phrase) ? "border-good/60" : undefined}
            />
          </Field>
          {errors.length > 0 && (
            <ul className="space-y-1 rounded-md border border-bad/40 bg-bad/10 px-3 py-2">
              {errors.map((d, i) => (
                <li key={i} className="flex gap-2 text-sm text-fg">
                  <SeverityIcon severity={d.severity} className="mt-0.5" />
                  <span>
                    {d.message} <span className="font-mono text-xs text-muted">{d.code}</span>
                  </span>
                </li>
              ))}
            </ul>
          )}
          <button type="submit" className="hidden" />
        </form>
      </DialogContent>
    </Dialog>
  );
}
