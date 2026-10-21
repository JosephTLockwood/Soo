import { useId } from "react";
import { cn } from "@/lib/cn";
import { Field, Input, Select } from "@/components/ui/controls";
import { parseNumber, type FieldDef, type FieldDraft, type FieldGroup } from "./schema";

function stepFor(e: React.KeyboardEvent) {
  return e.shiftKey ? 10 : e.altKey ? 0.1 : 1;
}

export function FieldInput({
  def,
  value,
  onChange,
  readOnly,
  error,
}: {
  def: FieldDef;
  value: string;
  onChange: (v: string) => void;
  readOnly?: boolean;
  error?: string;
}) {
  const id = useId();
  if (def.kind === "select") {
    const opts = def.options ?? [];
    const known = opts.some((o) => o.value === value);
    return (
      <Field label={def.label} unit={def.unit} htmlFor={id} error={error}>
        <Select
          ariaLabel={def.label}
          mono
          disabled={readOnly}
          value={value}
          onChange={onChange}
          options={known || !value ? opts : [...opts, { value, label: value, hint: "from file" }]}
        />
      </Field>
    );
  }
  const num = def.kind === "number" ? parseNumber(value) : undefined;
  const hint = def.hint && typeof num === "number" ? def.hint(num) : undefined;
  return (
    <Field label={def.label} unit={def.unit} htmlFor={id} error={error} hint={hint}>
      <Input
        id={id}
        value={value}
        readOnly={readOnly}
        inputMode={def.kind === "number" ? "decimal" : "text"}
        spellCheck={false}
        autoComplete="off"
        placeholder={def.placeholder ?? "—"}
        invalid={!!error}
        className={cn("font-mono tnum", def.kind === "number" && "text-right")}
        onChange={(e) => onChange(def.upper ? e.target.value.toUpperCase() : e.target.value)}
        onKeyDown={(e) => {
          if (readOnly || def.kind !== "number" || (e.key !== "ArrowUp" && e.key !== "ArrowDown")) return;
          e.preventDefault();
          const p = parseNumber(value);
          if (p === null) return;
          const next = (p ?? 0) +(e.key === "ArrowUp" ? 1 : -1) * stepFor(e);
          onChange(String(Math.round(next * 1e6) / 1e6));
        }}
      />
    </Field>
  );
}

export function FieldGroups({
  groups,
  draft,
  onChange,
  readOnly,
  errors,
}: {
  groups: FieldGroup[];
  draft: FieldDraft;
  onChange: (path: string, v: string) => void;
  readOnly?: boolean;
  errors: Record<string, string>;
}) {
  return (
    <div className="space-y-3">
      {groups.map((g, i) => (
        <fieldset key={i} className="min-w-0">
          {g.title && <legend className="mb-1.5 text-2xs font-semibold uppercase tracking-wider text-faint">{g.title}</legend>}
          <div className={cn("grid gap-2", g.cols === 4 ? "grid-cols-4 gap-x-1.5" : g.cols === 3 ? "grid-cols-3" : g.cols === 2 ? "grid-cols-2" : "grid-cols-1")}>
            {g.fields.map((f) => (
              <FieldInput
                key={f.path}
                def={f}
                value={draft[f.path] ?? ""}
                readOnly={readOnly}
                error={errors[f.path]}
                onChange={(v) => onChange(f.path, v)}
              />
            ))}
          </div>
        </fieldset>
      ))}
    </div>
  );
}
