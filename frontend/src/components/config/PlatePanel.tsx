import { Box, ChevronRight, Compass, Plus, Trash2 } from "lucide-react";
import { useEffect, useId, useState } from "react";
import type { OrientationSuggestion, PlateBead, PlatePart, PlateView, SliceSettings, UpAxis } from "@/api/types";
import { cn } from "@/lib/cn";
import { suggestionRows, unsupportedText } from "@/lib/orientation";
import { addPart, putPart, putSliceSettings, removePart, suggestOrientation } from "@/store/app";
import { Button, IconButton } from "@/components/ui/button";
import { Field, Input, Select, Switch } from "@/components/ui/controls";
import { Tooltip } from "@/components/ui/tooltip";
import { parseNumber } from "./schema";

/** A number that applies on blur or Enter (not on every keystroke: each change re-slices). */
function NumberField({
  label,
  unit,
  value,
  onCommit,
  hint,
  integer,
}: {
  label: string;
  unit?: string;
  value: number;
  onCommit: (v: number) => void;
  hint?: string;
  integer?: boolean;
}) {
  const id = useId();
  const [draft, setDraft] = useState(String(value));
  useEffect(() => setDraft(String(value)), [value]);
  const parsed = parseNumber(draft);
  const invalid = parsed === null || (integer && typeof parsed === "number" && !Number.isInteger(parsed));
  const commit = () => {
    if (typeof parsed === "number" && !invalid && parsed !== value) onCommit(parsed);
    else if (parsed === undefined || invalid) setDraft(String(value));
  };
  return (
    <Field label={label} unit={unit} htmlFor={id} hint={hint} error={invalid ? (integer ? "Whole number" : "Not a number") : null}>
      <Input
        id={id}
        value={draft}
        inputMode="decimal"
        autoComplete="off"
        spellCheck={false}
        invalid={invalid}
        className="text-right font-mono tnum"
        onChange={(e) => setDraft(e.target.value)}
        onBlur={commit}
        onKeyDown={(e) => {
          if (e.key === "Enter") commit();
          if (e.key === "Escape") setDraft(String(value));
        }}
      />
    </Field>
  );
}

const UP_LABEL: Record<UpAxis, string> = { "+Z": "+Z up", "-Z": "−Z up", "+Y": "+Y up", "-Y": "−Y up", "+X": "+X up", "-X": "−X up" };

function size(p: PlatePart) {
  return p.size_mm.map((v) => v.toFixed(0)).join(" × ") + " mm";
}

/** "Suggest orientation": every up axis and a few turns scored by unsupported area; one click applies. */
function OrientationSuggest({ part, upAxes }: { part: PlatePart; upAxes: UpAxis[] }) {
  const [result, setResult] = useState<OrientationSuggestion | null>(null);
  const [running, setRunning] = useState(false);
  // a changed part (or new settings) makes the scores stale
  useEffect(() => setResult(null), [part.id, part.up, part.rotate_deg, part.sha256]);
  const run = async () => {
    setRunning(true);
    try {
      setResult(await suggestOrientation(part.id));
    } finally {
      setRunning(false);
    }
  };
  if (!upAxes.length) return null;
  const rows = result ? suggestionRows(result.candidates) : [];
  return (
    <div className="space-y-1.5">
      <Button size="sm" variant="ghost" className="h-6 px-2" disabled={running} onClick={() => void run()}>
        <Compass />
        {running ? "Scoring…" : result ? "Score again" : "Suggest orientation"}
      </Button>
      {result && (
        <>
          <ul className="space-y-1" aria-label="Orientation candidates">
            {rows.map((c) => (
              <li key={`${c.up}@${c.rotate_deg}`} className="flex items-center gap-2 rounded border border-line bg-raised/60 px-2 py-1">
                <div className="min-w-0 flex-1">
                  <div className="flex items-baseline gap-1.5">
                    <span className="font-mono text-xs text-fg">
                      {UP_LABEL[c.up]} · {c.rotate_deg}°
                    </span>
                    {c.current && <span className="text-2xs text-faint">current</span>}
                    {c.fits === false && <span className="text-2xs text-warn">does not fit the work volume</span>}
                  </div>
                  <div className={cn("text-2xs tnum", c.unsupported_mm2 ? "text-warn" : "text-good")}>
                    {unsupportedText(c)} · {c.height_mm.toFixed(0)} mm tall
                  </div>
                </div>
                {!c.current && (
                  <Button size="sm" variant="ghost" className="h-6 shrink-0 px-2" onClick={() => void putPart(part.id, { up: c.up, rotate_deg: c.rotate_deg })}>
                    Apply
                  </Button>
                )}
              </li>
            ))}
          </ul>
          <p className="text-2xs leading-snug text-faint">
            Scored with planar layers and a vertical torch at {result.max_overhang_deg}° max overhang. Turning about the vertical does not
            change overhang; it decides the fit{result.volume_checked ? " in the [limits] work volume" : " (no [limits] to check against)"}.
          </p>
        </>
      )}
    </div>
  );
}

function PartRow({ part, upAxes, only }: { part: PlatePart; upAxes: UpAxis[]; only: boolean }) {
  const [open, setOpen] = useState(only);
  return (
    <li className="rounded-md border border-line bg-sunken/60">
      <div className="flex min-w-0 items-center gap-1.5 py-1 pl-1.5 pr-1">
        <button
          onClick={() => setOpen(!open)}
          aria-expanded={open}
          className="flex min-w-0 flex-1 items-center gap-1.5 rounded px-0.5 py-0.5 text-left hover:bg-hover/60"
        >
          <ChevronRight className={cn("size-3.5 shrink-0 text-faint transition-transform", open && "rotate-90 text-muted")} />
          <Box className="size-3.5 shrink-0 text-muted" />
          <span className="min-w-0 flex-1 truncate text-xs font-medium text-fg" title={part.name}>
            {part.name}
          </span>
          <span className="shrink-0 font-mono text-2xs text-faint tnum">{size(part)}</span>
        </button>
        <IconButton label={`Remove ${part.name}`} size="icon-sm" onClick={() => void removePart(part.id)}>
          <Trash2 />
        </IconButton>
      </div>
      {open && (
        <div className="space-y-2 border-t border-line px-2.5 pb-2.5 pt-2">
          <div className="grid grid-cols-2 gap-2">
            <Field label="Up axis">
              <Select
                ariaLabel="Up axis"
                mono
                value={part.up}
                onChange={(v) => void putPart(part.id, { up: v })}
                options={upAxes.map((a) => ({ value: a, label: UP_LABEL[a] }))}
              />
            </Field>
            <NumberField label="Turn" unit="deg" value={part.rotate_deg} onCommit={(v) => void putPart(part.id, { rotate_deg: v })} />
            <NumberField label="Centre X" unit="mm" value={part.x_mm} onCommit={(v) => void putPart(part.id, { x_mm: v })} />
            <NumberField label="Centre Y" unit="mm" value={part.y_mm} onCommit={(v) => void putPart(part.id, { y_mm: v })} />
          </div>
          <OrientationSuggest part={part} upAxes={upAxes} />
          <p className="text-2xs leading-snug text-faint">
            The part sits on Z 0 with its footprint centred at X, Y in the G-code frame (0, 0 is the work origin).
          </p>
          {part.notes.map((n) => (
            <p key={n} className="text-2xs leading-snug text-warn">
              {n}
            </p>
          ))}
        </div>
      )}
    </li>
  );
}

/** Tilt the torch into overhangs: on/off, and what it did (the limits are the config's [deposition]). */
function TiltRow({ s, stats, put }: { s: SliceSettings; stats: PlateView["stats"]; put: (u: Partial<SliceSettings>) => void }) {
  const active = stats.torch === "tilt";
  return (
    <div className="space-y-1 rounded-md border border-line bg-sunken px-2.5 py-2">
      <Switch checked={s.tilt_torch} onCheckedChange={(v) => put({ tilt_torch: v })} label={<span className="text-xs">Tilt the torch into overhangs</span>} />
      <p className={cn("text-2xs leading-snug", stats.flagged_beads ? "text-warn" : "text-faint")}>
        {!s.tilt_torch
          ? "Off: the torch stays vertical."
          : !active
            ? "Not applied: the config's Torch angles and overhang section is unknown."
            : `${stats.tilted_beads ?? 0} bead(s) tilted, up to ${(stats.max_tilt_deg ?? 0).toFixed(0)}°` +
              (stats.flagged_beads ? ` · ${stats.flagged_beads} beyond the overhang limits (see Problems)` : " · all within the overhang limits")}
      </p>
    </div>
  );
}

/** Which bead is in force: the config's Bead size (also the as-built check's) or, while that is
 * unknown, the slicer's own. */
function beadNote(bead: PlateBead | undefined): { text: string; warn: boolean } | null {
  if (!bead) return null;
  if (bead.source === "slicer")
    return { text: "Bead: the slicer's own. The config's Bead size is unknown, so the as-built collision check is not run.", warn: true };
  if (!bead.in_sync)
    return { text: "Bead: NOT the config's Bead size, which could not be sliced (see Problems).", warn: true };
  const how = bead.config_status === "verified" ? "verified: change it there" : bead.config_status;
  return { text: `Bead width and layer height are the config's Bead size (${how}), the same bead the as-built check models.`, warn: false };
}

function SettingsGrid({ s, stats, bead }: { s: SliceSettings; stats: PlateView["stats"]; bead?: PlateBead }) {
  const put = (update: Partial<SliceSettings>) => void putSliceSettings(update);
  const note = beadNote(bead);
  return (
    <div className="space-y-2.5">
      <div className="grid grid-cols-2 gap-2">
        <NumberField label="Bead width" unit="mm" value={s.bead_width_mm} onCommit={(v) => put({ bead_width_mm: v })} />
        <NumberField
          label="Layer height"
          unit="mm"
          value={s.layer_height_mm}
          onCommit={(v) => put({ layer_height_mm: v })}
          hint="= bead height"
        />
        <NumberField
          label="Step-over"
          unit="%"
          value={s.step_over_pct}
          onCommit={(v) => put({ step_over_pct: v })}
          hint={`${s.step_over_mm.toFixed(1)} mm`}
        />
        <NumberField label="Perimeters" value={s.perimeters} integer onCommit={(v) => put({ perimeters: v })} />
        <NumberField label="Weld speed" unit="mm/min" value={s.weld_feed_mm_min} onCommit={(v) => put({ weld_feed_mm_min: v })} />
        <NumberField label="Max overhang" unit="deg" value={s.max_overhang_deg} onCommit={(v) => put({ max_overhang_deg: v })} />
      </div>
      {note && <p className={cn("text-2xs leading-snug", note.warn ? "text-warn" : "text-faint")}>{note.text}</p>}
      <TiltRow s={s} stats={stats} put={put} />
      <div className="flex items-center justify-between gap-2 rounded-md border border-line bg-sunken px-2.5 py-2">
        <Switch checked={s.infill} onCheckedChange={(v) => put({ infill: v })} label={<span className="text-xs">Zig-zag infill</span>} />
        {s.infill && (
          <div className="w-[104px]">
            <NumberField label="Angle" unit="deg" value={s.infill_angle_deg} onCommit={(v) => put({ infill_angle_deg: v })} />
          </div>
        )}
      </div>
    </div>
  );
}

/** Parts dropped in as STEP/STL and how they are sliced. Every change re-slices the program. */
export function PlatePanel({ plate, open, onToggle }: { plate: PlateView; open: boolean; onToggle: () => void }) {
  const st = plate.stats;
  const summary = `${st.layers} layers · ${st.beads} beads · ${(st.weld_length_mm / 1000).toFixed(1)} m weld`;
  return (
    <section className="shrink-0 border-b border-line px-4 py-3" aria-label="Parts and slicing">
      <div className="flex min-w-0 items-center gap-2">
        <button onClick={onToggle} aria-expanded={open} aria-controls="sidebar-plate" className="-ml-1 flex items-center gap-1 rounded px-1 hover:bg-hover/60">
          <ChevronRight className={cn("size-3.5 text-faint transition-transform", open && "rotate-90 text-muted")} />
          <span className="caps">Parts &amp; slicing</span>
        </button>
        {!open && <span className="min-w-0 flex-1 truncate text-right font-mono text-2xs text-faint tnum">{summary}</span>}
        {open && (
          <Button size="sm" variant="ghost" className="ml-auto h-6 shrink-0 px-2" onClick={() => void addPart()}>
            <Plus />
            Add part…
          </Button>
        )}
      </div>
      {open && (
        <div id="sidebar-plate" className="mt-2 max-h-[46vh] space-y-3 overflow-y-auto scrollbar-thin">
          <ul className="space-y-1.5">
            {plate.parts.map((p) => (
              <PartRow key={p.id} part={p} upAxes={plate.up_axes} only={plate.parts.length === 1} />
            ))}
          </ul>
          <SettingsGrid s={plate.settings} stats={plate.stats} bead={plate.bead} />
          <Tooltip content="Model height vs. the height the layers build">
            <p className="font-mono text-2xs text-faint tnum">
              {summary} · {st.printed_height_mm.toFixed(1)} of {st.height_mm.toFixed(1)} mm
            </p>
          </Tooltip>
          <p className="text-2xs leading-snug text-faint">
            Example bead settings, not a qualified weld procedure. The slicer's findings are under Problems.
          </p>
        </div>
      )}
    </section>
  );
}
