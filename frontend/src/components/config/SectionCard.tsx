import { ChevronRight, CircleCheck, Loader2, Lock } from "lucide-react";
import { useEffect, useMemo, useRef, useState } from "react";
import type { ConfigSection, Diagnostic, SectionUpdate, Status } from "@/api/types";
import { cn } from "@/lib/cn";
import { putSection, putSettings, useApp } from "@/store/app";
import { SeverityIcon, StatusBadge } from "@/components/ui/badges";
import { Segmented, Switch, Textarea } from "@/components/ui/controls";
import { editorFor, type SectionEditor } from "./editors";
import { CellImportBar } from "./CellImport";
import { RobotLibraryBar } from "./RobotPicker";
import { TorchLibraryBar } from "./TorchPicker";
import { getPath } from "./schema";
import { VerifyDialog } from "./VerifyDialog";

interface Draft {
  status: Status;
  note: string;
  /** editor-specific form state, see editors.tsx */
  fields: unknown;
}

const mk = (s: ConfigSection, editor: SectionEditor<unknown>): Draft => ({ status: s.status, note: s.note ?? "", fields: editor.toDraft(s.values) });

const fmt = (v: unknown, d = 1) => (typeof v === "number" ? (Number.isInteger(v) ? String(v) : v.toFixed(d)) : "?");

/** One-line summary shown on the collapsed card. */
export function summarize(s: ConfigSection): string {
  const v = s.values ?? {};
  if (!Object.keys(v).length) return "no values";
  const f = (p: string) => getPath(v, p);
  switch (s.name) {
    case "markers":
      return `on ${f("deposit_on") ?? "?"} · off ${f("deposit_off") ?? "?"}`;
    case "tool":
      return `${f("torch_axis") ?? "?"} · TCP ${fmt(f("frame.x"))}, ${fmt(f("frame.y"))}, ${fmt(f("frame.z"))} mm`;
    case "base":
    case "work_frame":
      return `${fmt(f("frame.x"))}, ${fmt(f("frame.y"))}, ${fmt(f("frame.z"))} mm · ${fmt(f("frame.a"))}/${fmt(f("frame.b"))}/${fmt(f("frame.c"))}°`;
    case "orientation":
      return `A ${fmt(f("a"))}° · B ${fmt(f("b"))}° · C ${fmt(f("c"))}°`;
    case "speeds":
      return `weld ${fmt(f("weld_min_m_s"), 3)}–${fmt(f("weld_max_m_s"), 3)} · travel ${fmt(f("travel_m_s"), 3)} m/s`;
    case "limits": {
      const a = f("work_volume_min") as number[] | undefined, b = f("work_volume_max") as number[] | undefined;
      return a && b ? `${fmt(b[0] - a[0])} × ${fmt(b[1] - a[1])} × ${fmt(b[2] - a[2])} mm` : "incomplete";
    }
    case "load":
      return `${fmt(f("mass_kg"), 2)} kg`;
    case "weld":
      return String(f("interface") ?? "?");
    case "deposition":
      return `tilt ≤ ${fmt(f("max_tilt_deg"))}° · lead/lag ${fmt(f("lead_lag_deg"))}° · overhang flat ${fmt(f("overhang_limit_deg.flat"))}° / horizontal ${fmt(f("overhang_limit_deg.horizontal"))}°`;
    case "process":
      return `bead ${fmt(f("bead_width_mm"))} × ${fmt(f("bead_height_mm"))} mm · clearance ${fmt(f("clearance_mm"))} mm`;
    case "robot": {
      const dims = (f("dims") ?? {}) as Record<string, unknown>;
      return `${f("name") ?? "?"} · a2 ${fmt(dims.a2, 0)} · d4 ${fmt(dims.d4, 0)} mm`;
    }
    case "cell": {
      const boxes = Array.isArray(v.boxes) ? (v.boxes as { name?: unknown }[]) : [];
      return `${boxes.length} box${boxes.length === 1 ? "" : "es"}: ${boxes.map((b) => String(b?.name ?? "?")).join(", ")}`;
    }
    case "home":
      return [1, 2, 3, 4, 5, 6].map((i) => fmt(f(`axes.a${i}`), 0)).join(" / ") + "°";
    default:
      return `${Object.keys(v).length} values`;
  }
}

/** The API refuses line breaks / control characters in notes (they end up in KRL comments). */
export const oneLine = (s: string) => s.replace(/[\u0000-\u001f\u007f-\u009f\u2028\u2029]+/g, " ").replace(/ {2,}/g, " ").trim();

/** [krl] home_at_start / home_at_end, shown with the HOME axes they use. */
function HomeMoves() {
  const krl = useApp((s) => s.session?.config.krl);
  if (!krl) return null;
  const row = (key: "home_at_start" | "home_at_end", label: string, text: string) => (
    <div className="rounded-md border border-line bg-sunken px-2.5 py-2">
      <Switch checked={krl[key]} onCheckedChange={(v) => void putSettings({ krl: { [key]: v } })} label={<span className="text-xs text-fg">{label}</span>} />
      <p className="mt-1 pl-10 text-2xs leading-snug text-faint">{text}</p>
    </div>
  );
  return (
    <div className="space-y-2">
      {row("home_at_start", "Start from home", "The program goes to HOME, then to above the first point and straight down onto it.")}
      {row("home_at_end", "Return home at the end", "After the last point the torch lifts straight up, then the arm moves to HOME.")}
      <p className="text-2xs leading-snug text-faint">
        Written only where the robot check passes the way (joint limits, the cell, the part as built); otherwise Problems says why.
      </p>
    </div>
  );
}

type SaveState ="idle" | "pending" | "saving" | "saved" | "invalid" | "rejected";

const EDIT_IDLE_MS = 1500;

export function SectionCard({ section, open, onToggle }: { section: ConfigSection; open: boolean; onToggle: () => void }) {
  const editor = useMemo(() => editorFor({ name: section.name }), [section.name]);
  const [draft, setDraft] = useState<Draft>(() => mk(section, editor));
  const [diags, setDiags] = useState<Diagnostic[]>([]);
  const [save, setSave] = useState<SaveState>("idle");
  const [verifyOpen, setVerifyOpen] = useState(false);
  const editing = useRef(false);
  const seq = useRef(0);
  const timer = useRef<ReturnType<typeof setTimeout>>();
  const pending = useRef<Draft | null>(null);

  // Server changes flow into the form unless the user has unsent edits.
  useEffect(() => {
    if (!editing.current) setDraft(mk(section, editor));
  }, [section, editor]);
  useEffect(() => () => clearTimeout(timer.current), []);

  const latest = () => useApp.getState().session?.config.sections.find((s) => s.name === section.name) ?? section;
  const parsed = useMemo(() => editor.fromDraft(draft.fields, latest().values), [editor, draft.fields]);
  const locked = section.status === "verified" && draft.status === "verified";

  const send = async (d: Draft, extra: Partial<SectionUpdate> = {}): Promise<Diagnostic[] | null> => {
    const cur = latest();
    const { values, errors } = editor.fromDraft(d.fields, cur.values);
    if (Object.keys(errors).length) {
      setSave("invalid");
      return [];
    }
    const my = seq.current;
    setSave("saving");
    const verified = (extra.status ?? d.status) === "verified";
    const update: SectionUpdate = {
      status: d.status,
      values,
      note: oneLine(d.note),
      verified_by: verified ? cur.verified_by : null,
      verified_on: verified ? cur.verified_on : null,
      ...extra,
    };
    const r = await putSection(section.name, update);
    if (my !== seq.current) return null; // superseded by a newer edit
    if (r.ok) {
      editing.current = false;
      setDiags([]);
      setSave("saved");
      setDraft(mk(latest(), editor));
      setTimeout(() => setSave((s) => (s === "saved" ? "idle" : s)), 1600);
      return null;
    }
    setDiags(r.diagnostics);
    setSave("rejected");
    return r.diagnostics;
  };

  // Typing doesn't re-check on every keystroke ("1", "12", "120"): an edit applies when the
  // field loses focus, on Enter, or after a pause.
  const flush = () => {
    clearTimeout(timer.current);
    const next = pending.current;
    pending.current = null;
    if (next) void send(next);
  };

  const edit = (patch: Partial<Draft>, immediate = false) => {
    const next = { ...draft, ...patch };
    setDraft(next);
    editing.current = true;
    seq.current++;
    setSave("pending");
    clearTimeout(timer.current);
    pending.current = next;
    if (immediate) flush();
    else timer.current = setTimeout(flush, EDIT_IDLE_MS);
  };

  const setStatus = (s: Status) => {
    if (s === draft.status) return;
    if (s === "verified") {
      setVerifyOpen(true);
      return;
    }
    edit({ status: s }, true);
  };

  const confirmVerified = async (by: string, on: string) => {
    clearTimeout(timer.current);
    seq.current++;
    editing.current = true;
    const next = { ...draft, status: "verified" as Status };
    const r = await send(next, { status: "verified", verified_by: by, verified_on: on, reverify: true });
    if (r && r.length === 0) return [{ severity: "error" as const, code: "FORM", message: "Fix the invalid numbers first", line: null, text: null }];
    return r;
  };

  const required = section.required_for_mock ? "Needed for mock + production" : section.required_for_production ? "Needed for production" : null;

  return (
    <div className={cn("border-b border-line", open && "bg-raised/40")}>
      <button
        onClick={onToggle}
        aria-expanded={open}
        className="group flex w-full items-start gap-2 px-3 py-2.5 text-left hover:bg-hover/50 focus-visible:outline-offset-[-2px]"
      >
        <ChevronRight className={cn("mt-0.5 size-4 shrink-0 text-faint transition-transform", open && "rotate-90 text-muted")} />
        <div className="min-w-0 flex-1">
          <div className="flex items-center gap-2">
            <span className="truncate text-sm font-medium text-fg">{section.title}</span>
            <SaveDot state={save} />
          </div>
          {!open && <div className="truncate font-mono text-2xs text-faint tnum">{summarize(section)}</div>}
        </div>
        <StatusBadge status={section.status} />
      </button>
      {open && (
        <div className="space-y-3.5 px-3 pb-4 pl-9">
          <p className="text-xs leading-relaxed text-muted">{section.description}</p>
          <div className="flex items-center gap-2">
            <Segmented
              ariaLabel={`Status of ${section.title}`}
              size="sm"
              value={draft.status}
              onChange={setStatus}
              className="flex-1"
              options={[
                { value: "unknown", label: "Unknown", className: "data-[state=on]:text-bad" },
                { value: "mock", label: "Mock", className: "data-[state=on]:text-warn" },
                { value: "verified", label: "Verified", className: "data-[state=on]:text-good" },
              ]}
            />
          </div>
          {section.status === "verified" && (
            <div className="flex items-start gap-2 rounded-md border border-good/30 bg-good/[0.08] px-2.5 py-2 text-xs">
              <CircleCheck className="mt-px size-3.5 shrink-0 text-good" />
              <div className="min-w-0">
                <div className="text-fg">
                  Verified by <span className="font-medium">{section.verified_by ?? "?"}</span> on{" "}
                  <span className="font-mono tnum">{section.verified_on ?? "?"}</span>
                </div>
                <div className="mt-0.5 flex items-center gap-1 text-muted">
                  <Lock className="size-3" /> Values are locked. Set the status to Mock to edit them.
                </div>
              </div>
            </div>
          )}
          {draft.status === "unknown" && editor.hasValues(draft.fields) && (
            <p className="rounded-md border border-line bg-sunken px-2.5 py-1.5 text-xs text-muted">
              Status is <span className="font-semibold text-bad">Unknown</span>: these values are not used. Set Mock to use them for preview output.
            </p>
          )}
          {section.name === "robot" && <RobotLibraryBar section={section} />}
          {section.name === "tool" && <TorchLibraryBar section={section} />}
          {section.name === "cell" && <CellImportBar section={section} />}
          <div
            onBlur={flush}
            onKeyDown={(e) => {
              if (e.key === "Enter" && (e.target as HTMLElement).tagName === "INPUT") {
                e.preventDefault();
                flush();
              }
            }}
          >
            <editor.Render draft={draft.fields} readOnly={locked} errors={parsed.errors} onChange={(f) => edit({ fields: f })} />
          </div>
          {section.name === "home" && <HomeMoves />}
          <div>
            <label className="mb-1 block text-xs font-medium text-muted" htmlFor={`note-${section.name}`}>
              Note
            </label>
            <Textarea
              id={`note-${section.name}`}
              rows={Math.min(5, Math.max(2, Math.ceil((draft.note.length || 1) / 44)))}
              value={draft.note}
              // notes end up in KRL comments: one line, no control characters (the back end rejects them)
              onChange={(e) => edit({ note: e.target.value.replace(/[\u0000-\u001f\u007f-\u009f\u2028\u2029]+/g, " ") })}
              onBlur={flush}
              placeholder="Where the values came from"
              className="text-xs leading-relaxed"
            />
          </div>
          {diags.length > 0 && (
            <ul role="alert" className="space-y-1 rounded-md border border-bad/40 bg-bad/10 px-2.5 py-2">
              <li className="text-2xs font-semibold uppercase tracking-wide text-bad">Not applied — the back end rejected this</li>
              {diags.map((d, i) => (
                <li key={i} className="flex gap-2 text-xs text-fg">
                  <SeverityIcon severity={d.severity} className="mt-px size-3" />
                  <span>
                    {d.message} <span className="font-mono text-2xs text-muted">{d.code}</span>
                  </span>
                </li>
              ))}
            </ul>
          )}
          {required && <div className="text-2xs text-faint">{required}</div>}
        </div>
      )}
      <VerifyDialog
        open={verifyOpen}
        onOpenChange={setVerifyOpen}
        section={section}
        rows={editor.summary(parsed.values)}
        onConfirm={confirmVerified}
      />
    </div>
  );
}

function SaveDot({ state }: { state: SaveState }) {
  if (state === "idle") return null;
  if (state === "saving" || state === "pending")
    return <Loader2 aria-label="Saving" className={cn("size-3 shrink-0 text-muted", state === "saving" && "animate-spin")} />;
  if (state === "saved") return <CircleCheck aria-label="Applied" className="size-3 shrink-0 text-good" />;
  return (
    <span className="shrink-0 rounded bg-bad/15 px-1 text-2xs font-semibold text-bad">
      {state === "invalid" ? "invalid" : "not applied"}
    </span>
  );
}
