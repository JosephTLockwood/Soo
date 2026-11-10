const cache = new Map<number, Intl.NumberFormat>();

export function num(v: number, digits = 1): string {
  let f = cache.get(digits);
  if (!f) {
    f = new Intl.NumberFormat("en-US", { minimumFractionDigits: digits, maximumFractionDigits: digits });
    cache.set(digits, f);
  }
  return f.format(v);
}

export function int(v: number): string {
  return num(v, 0);
}

/** Length: mm below 10 m, metres above. */
export function length(mm: number): { value: string; unit: string } {
  if (Math.abs(mm) >= 10000) return { value: num(mm / 1000, 2), unit: "m" };
  return { value: num(mm, 1), unit: "mm" };
}

export function duration(s: number | null | undefined): { value: string; unit: string } {
  if (s == null || !Number.isFinite(s)) return { value: "—", unit: "" };
  if (s < 60) return { value: num(s, 0), unit: "s" };
  const total = Math.round(s);
  const m = Math.floor(total / 60);
  if (m < 60) return { value: `${m}:${String(total % 60).padStart(2, "0")}`, unit: "min" };
  const h = Math.floor(m / 60);
  return { value: `${h}:${String(m % 60).padStart(2, "0")}`, unit: "h" };
}

export const mmMinFromMs = (ms: number) => ms * 60000;

export function plural(n: number, one: string, many = one + "s"): string {
  return `${int(n)} ${n === 1 ? one : many}`;
}

export function todayIso(d = new Date()): string {
  const p = (n: number) => String(n).padStart(2, "0");
  return `${d.getFullYear()}-${p(d.getMonth() + 1)}-${p(d.getDate())}`;
}

export function baseName(path: string | null | undefined): string {
  if (!path) return "";
  return path.split(/[\\/]/).pop() ?? path;
}

/** Display name of the config: its file name, or the built-in example when it has no path. */
export function configLabel(path: string | null | undefined): string {
  return path ? baseName(path) : "Mock example (built-in)";
}

/** Seconds as m:ss (the progress pill and the planning bar). */
export function formatElapsed(s: number | undefined): string {
  const t = Math.max(0, Math.floor(s ?? 0));
  return `${Math.floor(t / 60)}:${String(t % 60).padStart(2, "0")}`;
}
