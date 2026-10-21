import { CheckCircle2, FolderInput, Info, OctagonX, X } from "lucide-react";
import { useEffect, useState } from "react";
import { cn } from "@/lib/cn";
import { dismissToast, useApp } from "@/store/app";
import { Button } from "@/components/ui/button";
import { Dialog, DialogContent } from "@/components/ui/dialog";
import { Field, Input } from "@/components/ui/controls";

export function PathPromptDialog() {
  const p = useApp((s) => s.pathPrompt);
  const [value, setValue] = useState("");
  useEffect(() => setValue(p?.initial ?? ""), [p]);
  if (!p) return null;
  return (
    <Dialog open onOpenChange={(o) => !o && p.resolve(null)}>
      <DialogContent
        title={p.title}
        description={p.description}
        icon={
          <div className="flex size-9 items-center justify-center rounded-lg border border-line-strong bg-raised">
            <FolderInput className="size-[18px] text-muted" />
          </div>
        }
        footer={
          <>
            <Button variant="ghost" onClick={() => p.resolve(null)}>
              Cancel
            </Button>
            <Button variant="primary" disabled={!value.trim()} onClick={() => p.resolve(value.trim())}>
              {p.confirm}
            </Button>
          </>
        }
      >
        <form
          onSubmit={(e) => {
            e.preventDefault();
            if (value.trim()) p.resolve(value.trim());
          }}
        >
          <Field label={p.label} htmlFor="path-prompt">
            <Input id="path-prompt" autoFocus value={value} onChange={(e) => setValue(e.target.value)} placeholder={p.placeholder} className="font-mono" spellCheck={false} />
          </Field>
        </form>
      </DialogContent>
    </Dialog>
  );
}

export function Toasts() {
  const toasts = useApp((s) => s.toasts);
  return (
    <div className="pointer-events-none fixed bottom-4 right-4 z-[80] flex w-[360px] flex-col gap-2" aria-live="polite">
      {toasts.map((t) => (
        <div
          key={t.id}
          className={cn(
            "pointer-events-auto flex animate-slide-up gap-2.5 rounded-lg border bg-raised px-3 py-2.5 shadow-pop",
            t.kind === "error" ? "border-bad/50" : "border-line-strong",
          )}
        >
          {t.kind === "error" ? (
            <OctagonX className="mt-0.5 size-4 shrink-0 text-bad" />
          ) : t.kind === "success" ? (
            <CheckCircle2 className="mt-0.5 size-4 shrink-0 text-good" />
          ) : (
            <Info className="mt-0.5 size-4 shrink-0 text-info" />
          )}
          <div className="min-w-0 flex-1">
            <div className="text-sm font-medium text-fg">{t.title}</div>
            {t.detail && <div className="mt-0.5 break-words text-xs text-muted">{t.detail}</div>}
          </div>
          <button aria-label="Dismiss" onClick={() => dismissToast(t.id)} className="-mr-1 -mt-0.5 self-start rounded p-1 text-faint hover:bg-hover hover:text-fg">
            <X className="size-3.5" />
          </button>
        </div>
      ))}
    </div>
  );
}

export function DropOverlay({ active }: { active: boolean }) {
  if (!active) return null;
  return (
    <div className="pointer-events-none fixed inset-0 z-[90] flex animate-fade-in items-center justify-center bg-bg/80">
      <div className="rounded-2xl border-2 border-dashed border-accent bg-panel/90 px-12 py-10 text-center shadow-pop">
        <div className="text-lg font-semibold text-fg">Drop to open G-code</div>
        <div className="mt-1 text-sm text-muted">The file is read locally and sent to the converter</div>
      </div>
    </div>
  );
}
