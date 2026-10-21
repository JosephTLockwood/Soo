import { Plus, Trash2 } from "lucide-react";
import type { ConfigSection } from "@/api/types";
import { cn } from "@/lib/cn";
import { Button } from "@/components/ui/button";
import { Input } from "@/components/ui/controls";
import { FieldGroups } from "./fields";
import { fromFieldDraft, getPath, parseNumber, SECTION_SCHEMAS, toFieldDraft, type FieldDraft, type FieldGroup } from "./schema";

export interface SummaryRow {
  label: string;
  value: string;
  unit?: string;
}

export interface EditorProps<D> {
  draft: D;
  onChange: (d: D) => void;
  readOnly: boolean;
  errors: Record<string, string>;
}

/** How a config section's `values` are edited. New sections fall back to the key/value editor. */
export interface SectionEditor<D> {
  toDraft(values: Record<string, unknown>): D;
  fromDraft(d: D, base: Record<string, unknown>): { values: Record<string, unknown>; errors: Record<string, string> };
  hasValues(d: D): boolean;
  summary(values: Record<string, unknown>): SummaryRow[];
  Render(props: EditorProps<D>): JSX.Element;
}

// ---- schema-driven fields (most sections)

function schemaEditor(groups: FieldGroup[]): SectionEditor<FieldDraft> {
  return {
    toDraft: (values) => toFieldDraft(groups, values),
    fromDraft: (d, base) => fromFieldDraft(groups, d, base),
    hasValues: (d) => Object.values(d).some((v) => v.trim() !== ""),
    summary: (values) =>
      groups.flatMap((g) =>
        g.fields.map((f) => {
          const v = getPath(values, f.path);
          return { label: `${g.title ? g.title.split(" (")[0] + " " : ""}${f.label}`, value: v == null || v === "" ? "—" : String(v), unit: f.unit };
        }),
      ),
    Render: ({ draft, onChange, readOnly, errors }) => (
      <FieldGroups groups={groups} draft={draft} readOnly={readOnly} errors={errors} onChange={(path, v) => onChange({ ...draft, [path]: v })} />
    ),
  };
}

// ---- [cell] boxes: a small table of named boxes

interface BoxRow {
  name: string;
  min: string[];
  max: string[];
}

const AX = ["X", "Y", "Z"];

const boxesEditor: SectionEditor<BoxRow[]> = {
  toDraft: (values) =>
    (Array.isArray(values.boxes) ? values.boxes : []).map((b) => {
      const o = (b ?? {}) as Record<string, unknown>;
      const vec = (v: unknown) => [0, 1, 2].map((k) => (Array.isArray(v) && v[k] != null ? String(v[k]) : ""));
      return { name: String(o.name ?? ""), min: vec(o.min), max: vec(o.max) };
    }),
  fromDraft: (rows, base) => {
    const errors: Record<string, string> = {};
    const boxes = rows.map((r, i) => {
      const vec = (xs: string[], which: string) =>
        xs.map((x, k) => {
          const n = parseNumber(x);
          if (typeof n !== "number") errors[`${i}.${which}.${k}`] = n === null ? "Not a number" : "Required";
          return typeof n === "number" ? n : 0;
        });
      if (!r.name.trim()) errors[`${i}.name`] = "Name required";
      const min = vec(r.min, "min");
      const max = vec(r.max, "max");
      if (min.some((m, k) => m >= max[k]) && !Object.keys(errors).some((e) => e.startsWith(`${i}.`)))
        errors[`${i}.range`] = "Each min must be below its max";
      return { name: r.name.trim(), min, max };
    });
    return { values: { ...structuredClone(base), boxes }, errors };
  },
  hasValues: (rows) => rows.length > 0,
  summary: (values) =>
    (Array.isArray(values.boxes) ? values.boxes : []).map((b) => {
      const o = (b ?? {}) as { name?: unknown; min?: unknown; max?: unknown };
      const f = (v: unknown) => (Array.isArray(v) ? v.join(", ") : "?");
      return { label: String(o.name ?? "box"), value: `[${f(o.min)}] → [${f(o.max)}]`, unit: "mm" };
    }),
  Render: ({ draft, onChange, readOnly, errors }) => {
    const set = (i: number, patch: Partial<BoxRow>) => onChange(draft.map((r, k) => (k === i ? { ...r, ...patch } : r)));
    return (
      <div className="space-y-3">
        {draft.length === 0 && <p className="text-xs text-faint">No boxes.</p>}
        {draft.map((r, i) => {
          const rowErr = Object.entries(errors).find(([k]) => k.startsWith(`${i}.`))?.[1];
          return (
            <fieldset key={i} className="min-w-0 space-y-1.5">
              <div className="flex items-center gap-2">
                <Input
                  aria-label={`Box ${i + 1} name`}
                  value={r.name}
                  readOnly={readOnly}
                  placeholder="name"
                  invalid={!!errors[`${i}.name`]}
                  onChange={(e) => set(i, { name: e.target.value })}
                  className="h-7"
                />
                {!readOnly && (
                  <button
                    aria-label={`Remove ${r.name || "box"}`}
                    onClick={() => onChange(draft.filter((_, k) => k !== i))}
                    className="rounded p-1 text-faint hover:bg-hover hover:text-bad"
                  >
                    <Trash2 className="size-3.5" />
                  </button>
                )}
              </div>
              {(["min", "max"] as const).map((which) => (
                <div key={which} className="grid grid-cols-[28px_1fr_1fr_1fr] items-center gap-1.5">
                  <span className="font-mono text-2xs text-faint">{which}</span>
                  {AX.map((a, k) => (
                    <Input
                      key={a}
                      aria-label={`Box ${i + 1} ${which} ${a} (mm)`}
                      value={r[which][k]}
                      readOnly={readOnly}
                      placeholder={a}
                      inputMode="decimal"
                      invalid={!!errors[`${i}.${which}.${k}`]}
                      onChange={(e) => set(i, { [which]: r[which].map((x, j) => (j === k ? e.target.value : x)) } as Partial<BoxRow>)}
                      className="h-7 text-right font-mono tnum"
                    />
                  ))}
                </div>
              ))}
              {rowErr && <p className="text-2xs text-bad">{rowErr}</p>}
            </fieldset>
          );
        })}
        <p className="text-2xs text-faint">Box corners in mm.</p>
        {!readOnly && (
          <Button size="sm" variant="ghost" onClick={() => onChange([...draft, { name: "", min: ["", "", ""], max: ["", "", ""] }])}>
            <Plus />
            Add box
          </Button>
        )}
      </div>
    );
  },
};

// ---- fallback: plain key / value rows (values shown as JSON)

interface KvRow {
  key: string;
  value: string;
}

function showValue(v: unknown) {
  return typeof v === "string" ? v : JSON.stringify(v);
}

const keyValueEditor: SectionEditor<KvRow[]> = {
  toDraft: (values) => Object.entries(values).map(([key, v]) => ({ key, value: showValue(v) })),
  fromDraft: (rows) => {
    const values: Record<string, unknown> = {};
    const errors: Record<string, string> = {};
    rows.forEach((r, i) => {
      const k = r.key.trim();
      if (!k) {
        if (r.value.trim()) errors[`${i}`] = "Key required";
        return;
      }
      if (k in values) errors[`${i}`] = "Duplicate key";
      const t = r.value.trim();
      if (t === "") return;
      try {
        values[k] = JSON.parse(t); // numbers, true/false, [..], {..}
      } catch {
        values[k] = r.value; // anything else is a string
      }
    });
    return { values, errors };
  },
  hasValues: (rows) => rows.some((r) => r.value.trim() !== ""),
  summary: (values) => Object.entries(values).map(([k, v]) => ({ label: k, value: showValue(v) })),
  Render: ({ draft, onChange, readOnly, errors }) => (
    <div className="space-y-1.5">
      <p className="text-2xs text-faint">This section has no dedicated editor. Values are JSON (numbers, true/false, [..], {"{..}"}); anything else is text.</p>
      {draft.map((r, i) => (
        <div key={i}>
          <div className="grid grid-cols-[0.8fr_1.2fr_auto] items-center gap-1.5">
            <Input
              aria-label={`Key ${i + 1}`}
              value={r.key}
              readOnly={readOnly}
              placeholder="key"
              onChange={(e) => onChange(draft.map((x, k) => (k === i ? { ...x, key: e.target.value } : x)))}
              className="h-7 font-mono"
            />
            <Input
              aria-label={`Value of ${r.key || `key ${i + 1}`}`}
              value={r.value}
              readOnly={readOnly}
              placeholder="value"
              invalid={!!errors[`${i}`]}
              onChange={(e) => onChange(draft.map((x, k) => (k === i ? { ...x, value: e.target.value } : x)))}
              className="h-7 font-mono"
            />
            {!readOnly ? (
              <button aria-label={`Remove ${r.key || "row"}`} onClick={() => onChange(draft.filter((_, k) => k !== i))} className="rounded p-1 text-faint hover:bg-hover hover:text-bad">
                <Trash2 className="size-3.5" />
              </button>
            ) : (
              <span />
            )}
          </div>
          {errors[`${i}`] && <p className="mt-0.5 text-2xs text-bad">{errors[`${i}`]}</p>}
        </div>
      ))}
      {!readOnly && (
        <Button size="sm" variant="ghost" className={cn(draft.length === 0 && "-ml-1")} onClick={() => onChange([...draft, { key: "", value: "" }])}>
          <Plus />
          Add value
        </Button>
      )}
    </div>
  ),
};

/** Dedicated editor when the front end knows the section, else the key/value fallback. */
export function editorFor(section: Pick<ConfigSection, "name">): SectionEditor<unknown> {
  if (section.name === "cell") return boxesEditor as SectionEditor<unknown>;
  const groups = SECTION_SCHEMAS[section.name];
  if (groups) return schemaEditor(groups) as SectionEditor<unknown>;
  return keyValueEditor as SectionEditor<unknown>;
}
