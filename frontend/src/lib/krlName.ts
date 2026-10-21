/** KRL module names: letter or underscore first, then letters/digits/underscore, 24 chars max. */
export const KRL_NAME_RE = /^[A-Za-z_][A-Za-z0-9_]{0,23}$/;

/** Returns a human reason when `name` is not a valid KRL module name, else null. */
export function validateKrlName(name: string): string | null {
  if (name.length === 0) return "Enter a module name";
  if (name.length > 24) return `Too long (${name.length}/24 characters)`;
  if (!/^[A-Za-z_]/.test(name)) return "Must start with a letter or underscore";
  const bad = name.match(/[^A-Za-z0-9_]/);
  if (bad) return `"${bad[0]}" is not allowed (letters, digits and _ only)`;
  return KRL_NAME_RE.test(name) ? null : "Not a valid KRL name";
}

/** "square.gcode" → "A3D_SQUARE". Always returns a valid KRL name. */
export function defaultModuleName(fileName: string | null | undefined): string {
  const base = (fileName ?? "").split(/[\\/]/).pop() ?? "";
  const stem = base.includes(".") ? base.slice(0, base.lastIndexOf(".")) : base;
  const clean = stem
    .toUpperCase()
    .replace(/[^A-Z0-9_]+/g, "_")
    .replace(/_+/g, "_")
    .replace(/^_|_$/g, "");
  return ("A3D_" + (clean || "PROGRAM")).slice(0, 24).replace(/_+$/, "");
}
