// Field layout per config section ("Section values" table in docs/API.md).
// Paths address into `values`: "frame.x" → values.frame.x, "work_volume_min.0" → values.work_volume_min[0].

export type FieldKind = "number" | "text" | "select";

export interface FieldDef {
  path: string;
  label: string;
  kind: FieldKind;
  unit?: string;
  options?: { value: string; label: string; hint?: string }[];
  /** live hint under the field, e.g. m/s → mm/min */
  hint?: (v: number) => string;
  placeholder?: string;
  /** text fields: force upper case (M-codes) */
  upper?: boolean;
}

export interface FieldGroup {
  title?: string;
  cols: 1 | 2 | 3 | 4;
  fields: FieldDef[];
}

const n = (path: string, label: string, unit: string, extra: Partial<FieldDef> = {}): FieldDef => ({
  path,
  label,
  kind: "number",
  unit,
  ...extra,
});

const frame = (p: string): FieldGroup[] => [
  { title: "Position", cols: 3, fields: [n(`${p}.x`, "X", "mm"), n(`${p}.y`, "Y", "mm"), n(`${p}.z`, "Z", "mm")] },
  { title: "Rotation (KUKA A/B/C)", cols: 3, fields: [n(`${p}.a`, "A", "deg"), n(`${p}.b`, "B", "deg"), n(`${p}.c`, "C", "deg")] },
];

const mmMin = (v: number) => `= ${Math.round(v * 60000).toLocaleString("en-US")} mm/min`;

const AXES = ["+X", "-X", "+Y", "-Y", "+Z", "-Z"].map((a) => ({ value: a, label: a }));

const joints = (p: string, unit: string) => [1, 2, 3, 4, 5, 6].map((i) => n(`${p}.${i - 1}`, `A${i}`, unit));

export const SECTION_SCHEMAS: Record<string, FieldGroup[]> = {
  process: [
    {
      title: "Bead and clearance",
      cols: 3,
      fields: [n("bead_width_mm", "Width", "mm"), n("bead_height_mm", "Height", "mm"), n("clearance_mm", "Clearance", "mm")],
    },
    {
      title: "Wire (optional)",
      cols: 2,
      fields: [n("wire_diameter_mm", "Diameter", "mm"), n("wire_feed_m_min", "Feed speed", "m/min")],
    },
    {
      title: "Arc (optional)",
      cols: 3,
      fields: [n("current_a", "Current", "A"), n("voltage_v", "Voltage", "V"), n("job_number", "Job no.", "")],
    },
    {
      title: "Shielding gas (optional)",
      cols: 2,
      fields: [
        { path: "shielding_gas", label: "Gas", kind: "text", placeholder: "from the weld procedure" },
        n("gas_flow_l_min", "Flow", "l/min"),
      ],
    },
  ],
  robot: [
    {
      cols: 1,
      fields: [
        { path: "name", label: "Model", kind: "text", placeholder: "KR 6 R1840-2 arc HW" },
        { path: "source", label: "Source of the numbers", kind: "text", placeholder: "data sheet / CAD / measured" },
      ],
    },
    {
      title: "Link dimensions",
      cols: 3,
      fields: ["d1", "a1", "a2", "a3", "d4", "d6"].map((k) => n(`dims.${k}`, k, "mm")),
    },
    {
      title: "Joint limits (min / max)",
      cols: 4,
      fields: [1, 2, 3, 4, 5, 6].flatMap((i) => [n(`joint_limits_deg.${i - 1}.0`, `A${i} min`, "deg"), n(`joint_limits_deg.${i - 1}.1`, `A${i} max`, "deg")]),
    },
    { title: "Max joint speed (optional)", cols: 3, fields: joints("max_speed_deg_s", "deg/s") },
    { title: "Home position (optional)", cols: 3, fields: joints("home_joints", "deg") },
    {
      title: "Wrist (A5) thresholds",
      cols: 2,
      fields: [n("wrist_singularity_deg", "Error below", "deg"), n("wrist_warning_deg", "Warning below", "deg")],
    },
  ],
  deposition: [
    {
      title: "Torch",
      cols: 2,
      fields: [n("max_tilt_deg", "Max tilt from vertical", "deg"), n("lead_lag_deg", "Lead (+) / lag (−)", "deg")],
    },
    {
      title: "Steepest overhang per weld position",
      cols: 4,
      fields: [
        n("overhang_limit_deg.flat", "Flat", "deg"),
        n("overhang_limit_deg.horizontal", "Horizontal", "deg"),
        n("overhang_limit_deg.vertical_up", "Vertical-up", "deg"),
        n("overhang_limit_deg.overhead", "Overhead", "deg"),
      ],
    },
  ],
  markers: [
    {
      cols: 2,
      fields: [
        { path: "deposit_on", label: "Deposit on", kind: "text", placeholder: "M100", upper: true },
        { path: "deposit_off", label: "Deposit off", kind: "text", placeholder: "M101", upper: true },
      ],
    },
  ],
  tool: [
    {
      cols: 1,
      fields: [{ path: "torch_axis", label: "Tool axis along the wire", kind: "select", options: AXES }],
    },
    ...frame("frame"),
  ],
  load: [
    { cols: 1, fields: [n("mass_kg", "Mass", "kg")] },
    { title: "Centre of gravity", cols: 3, fields: [n("cog.x", "X", "mm"), n("cog.y", "Y", "mm"), n("cog.z", "Z", "mm")] },
    { title: "Inertia", cols: 3, fields: [n("inertia.x", "X", "kg·m²"), n("inertia.y", "Y", "kg·m²"), n("inertia.z", "Z", "kg·m²")] },
  ],
  base: frame("frame"),
  work_frame: frame("frame"),
  orientation: [{ title: "Torch orientation in the work frame", cols: 3, fields: [n("a", "A", "deg"), n("b", "B", "deg"), n("c", "C", "deg")] }],
  home: [
    {
      title: "Axis angles",
      cols: 3,
      fields: [1, 2, 3, 4, 5, 6].map((i) => n(`axes.a${i}`, `A${i}`, "deg")),
    },
  ],
  speeds: [
    {
      title: "Weld ($VEL.CP while depositing)",
      cols: 2,
      fields: [n("weld_min_m_s", "Min", "m/s", { hint: mmMin }), n("weld_max_m_s", "Max", "m/s", { hint: mmMin })],
    },
    {
      title: "Travel (arc off)",
      cols: 2,
      fields: [n("travel_m_s", "Rapid (G0)", "m/s", { hint: mmMin }), n("travel_max_m_s", "G1 max", "m/s", { hint: mmMin })],
    },
  ],
  limits: [
    {
      title: "Minimum corner",
      cols: 3,
      fields: [n("work_volume_min.0", "X", "mm"), n("work_volume_min.1", "Y", "mm"), n("work_volume_min.2", "Z", "mm")],
    },
    {
      title: "Maximum corner",
      cols: 3,
      fields: [n("work_volume_max.0", "X", "mm"), n("work_volume_max.1", "Y", "mm"), n("work_volume_max.2", "Z", "mm")],
    },
  ],
  weld: [
    {
      cols: 1,
      fields: [
        {
          path: "interface",
          label: "Interface",
          kind: "select",
          options: [
            { value: "mock", label: "mock", hint: "BOOL flag, no I/O" },
            { value: "unknown", label: "unknown", hint: "not decided" },
          ],
        },
      ],
    },
  ],
};

export function getPath(obj: unknown, path: string): unknown {
  let cur: unknown = obj;
  for (const k of path.split(".")) {
    if (cur == null || typeof cur !== "object") return undefined;
    cur = (cur as Record<string, unknown>)[k];
  }
  return cur;
}

/** Immutable set; numeric keys create arrays. `undefined` deletes the key. */
export function setPath(obj: Record<string, unknown>, path: string, value: unknown): Record<string, unknown> {
  const keys = path.split(".");
  const rec = (cur: unknown, i: number): unknown => {
    const k = keys[i];
    const isIdx = /^\d+$/.test(k);
    const base: Record<string, unknown> | unknown[] = Array.isArray(cur)
      ? [...cur]
      : cur && typeof cur === "object"
        ? { ...(cur as Record<string, unknown>) }
        : isIdx
          ? []
          : {};
    const container = base as Record<string, unknown>;
    if (i === keys.length - 1) {
      if (value === undefined && !Array.isArray(base)) delete container[k];
      else container[k] = value;
    } else container[k] = rec(container[k], i + 1);
    return base;
  };
  return rec(obj, 0) as Record<string, unknown>;
}

export type FieldDraft = Record<string, string>;

export function toFieldDraft(groups: FieldGroup[], values: Record<string, unknown>): FieldDraft {
  const out: FieldDraft = {};
  for (const g of groups)
    for (const f of g.fields) {
      const v = getPath(values, f.path);
      out[f.path] = v == null ? "" : String(v);
    }
  return out;
}

export function parseNumber(s: string): number | undefined | null {
  const t = s.trim().replace(",", ".");
  if (t === "") return undefined;
  const v = Number(t);
  return Number.isFinite(v) ? v : null;
}

/**
 * Build `values` from the field strings, starting from the server's values so keys the
 * UI doesn't know are kept. Returns field errors for unparseable numbers.
 * Empty fields are left out. Array-valued fields (paths ending in an index, e.g. a Vec3 or a
 * joint list) are all-or-nothing: all empty leaves the array out, partly filled is an error.
 */
export function fromFieldDraft(
  groups: FieldGroup[],
  draft: FieldDraft,
  base: Record<string, unknown>,
): { values: Record<string, unknown>; errors: Record<string, string> } {
  let values: Record<string, unknown> = structuredClone(base);
  const errors: Record<string, string> = {};
  // parent path -> [{index, path, value}]
  const arrays = new Map<string, { index: number; path: string; value: unknown }[]>();
  for (const g of groups)
    for (const f of g.fields) {
      const raw = draft[f.path] ?? "";
      let v: unknown;
      if (f.kind === "number") {
        const p = parseNumber(raw);
        if (p === null) {
          errors[f.path] = "Not a number";
          continue;
        }
        v = p;
      } else v = raw.trim() === "" ? undefined : raw.trim();
      const m = f.path.match(/^(.*)\.(\d+)$/);
      if (m) {
        const list = arrays.get(m[1]) ?? [];
        list.push({ index: Number(m[2]), path: f.path, value: v });
        arrays.set(m[1], list);
      } else values = setPath(values, f.path, v);
    }
  // innermost arrays first, so nested lists (joint limit pairs) assemble bottom-up
  const parents = [...arrays.keys()].sort((x, y) => y.split(".").length - x.split(".").length);
  for (const parent of parents) {
    const items = arrays.get(parent)!;
    const filled = items.filter((it) => it.value !== undefined);
    let arr: unknown[] | undefined;
    if (filled.length === items.length) {
      arr = [];
      for (const it of items) arr[it.index] = it.value;
    } else if (filled.length > 0) {
      for (const it of items) if (it.value === undefined) errors[it.path] = "Fill all or none";
    }
    const m = parent.match(/^(.*)\.(\d+)$/);
    if (m) {
      // this array is itself an item of an outer array
      const list = arrays.get(m[1]) ?? [];
      list.push({ index: Number(m[2]), path: parent, value: arr });
      arrays.set(m[1], list);
      if (!parents.includes(m[1])) parents.push(m[1]);
    } else values = setPath(values, parent, arr);
  }
  // drop objects that ended up empty
  for (const [k, v] of Object.entries(values))
    if (v && typeof v === "object" && !Array.isArray(v) && Object.keys(v).length === 0) delete values[k];
  return { values, errors };
}
