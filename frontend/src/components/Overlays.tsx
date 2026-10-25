import { Boxes, CheckCircle2, FilePlus2, FolderInput, Info, OctagonX, Replace, X } from "lucide-react";
import { useEffect, useState, type ReactNode } from "react";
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
            {t.action && (
              <Button
                variant="primary"
                size="sm"
                className="mt-2"
                onClick={() => {
                  dismissToast(t.id);
                  t.action?.run();
                }}
              >
                {t.action.label}
              </Button>
            )}
          </div>
          <button aria-label="Dismiss" onClick={() => dismissToast(t.id)} className="-mr-1 -mt-0.5 self-start rounded p-1 text-faint hover:bg-hover hover:text-fg">
            <X className="size-3.5" />
          </button>
        </div>
      ))}
    </div>
  );
}

export type DropTargets = "open" | "replace" | "add-replace";

function DropTarget({ active, icon, title, detail }: { active: boolean; icon: ReactNode; title: string; detail: string }) {
  return (
    <div
      className={cn(
        "flex min-w-0 flex-1 flex-col items-center justify-center rounded-2xl border-2 border-dashed px-10 py-12 text-center transition-colors",
        active ? "border-accent bg-accent/10 shadow-pop" : "border-line-strong bg-panel/70",
      )}
    >
      <div
        className={cn(
          "mb-3 flex size-11 items-center justify-center rounded-xl border",
          active ? "border-accent/50 bg-accent/15 text-accent" : "border-line bg-raised text-muted",
        )}
      >
        {icon}
      </div>
      <div className={cn("text-lg font-semibold", active ? "text-fg" : "text-muted")}>{title}</div>
      <div className="mt-1 max-w-[340px] text-sm text-muted">{detail}</div>
    </div>
  );
}

/** Shown while files are dragged over the window. The drop itself is handled in App (useFileDrop). */
export function DropOverlay({
  active,
  zone,
  targets,
  current,
}: {
  active: boolean;
  zone: "add" | "replace";
  targets: DropTargets;
  current: string | null;
}) {
  if (!active) return null;
  return (
    <div className="pointer-events-none fixed inset-0 z-[90] flex animate-fade-in items-center justify-center gap-4 bg-bg/85 p-10">
      {targets === "open" ? (
        <div className="flex w-full max-w-[640px]">
          <DropTarget
            active
            icon={<FilePlus2 className="size-5" />}
            title="Drop to open"
            detail="G-code (.gcode, .nc, .txt), or a part to slice (.step, .stp, .stl)"
          />
        </div>
      ) : (
        <div className={cn("flex h-full max-h-[420px] w-full gap-4", targets === "replace" && "max-w-[640px]")}>
          {targets === "add-replace" && (
            <DropTarget
              active={zone === "add"}
              icon={<Boxes className="size-5" />}
              title="Add to plate"
              detail="Slice this part together with the parts already loaded. STEP or STL only."
            />
          )}
          <DropTarget
            active={zone === "replace"}
            icon={<Replace className="size-5" />}
            title="Replace"
            detail={current ? `Close ${current} and open the dropped file instead` : "Open the dropped file instead"}
          />
        </div>
      )}
    </div>
  );
}

/** Opening a part (Open… button) while parts are on the plate: add it or start over. */
export function PlateChoiceDialog() {
  const c = useApp((s) => s.plateChoice);
  const parts = useApp((s) => s.session?.plate?.parts);
  if (!c) return null;
  const names = (parts ?? []).map((p) => p.name);
  return (
    <Dialog open onOpenChange={(o) => !o && c.resolve(null)}>
      <DialogContent
        title={`Open ${c.name}`}
        description={`On the plate now: ${names.join(", ")}`}
        icon={
          <div className="flex size-9 items-center justify-center rounded-lg border border-line-strong bg-raised">
            <Boxes className="size-[18px] text-muted" />
          </div>
        }
        footer={
          <>
            <Button variant="ghost" onClick={() => c.resolve(null)}>
              Cancel
            </Button>
            <Button variant="secondary" onClick={() => c.resolve("replace")}>
              <Replace />
              Replace
            </Button>
            <Button variant="primary" autoFocus onClick={() => c.resolve("add")}>
              <Boxes />
              Add to plate
            </Button>
          </>
        }
      >
        <p className="text-sm text-muted">
          <span className="font-medium text-fg">Add to plate</span> slices it together with the parts already loaded, placed beside
          them. <span className="font-medium text-fg">Replace</span> starts a new plate with only this part.
        </p>
      </DialogContent>
    </Dialog>
  );
}
