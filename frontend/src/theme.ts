// Two looks for one layout: Graphite (dark) and Blueprint (light). Every visual difference is
// a CSS token in index.css; nothing here may move things around between the two.

export type ThemeName = "graphite" | "blueprint";
/** What the user picked in the top bar. "system" follows prefers-color-scheme. */
export type ThemeMode = "system" | "light" | "dark";

export const THEME_FOR: Record<"light" | "dark", ThemeName> = { light: "blueprint", dark: "graphite" };

/** Path line widths in px (look only). */
export const LINE_WIDTHS: Record<ThemeName, { weld: number; travel: number }> = {
  graphite: { weld: 3.2, travel: 1.5 },
  blueprint: { weld: 2.8, travel: 1.3 },
};

export function isThemeMode(v: unknown): v is ThemeMode {
  return v === "system" || v === "light" || v === "dark";
}

const darkQuery = () =>
  typeof window !== "undefined" ? window.matchMedia?.("(prefers-color-scheme: dark)") : undefined;

export function systemPrefersDark(): boolean {
  return darkQuery()?.matches ?? true;
}

export function resolveTheme(mode: ThemeMode): ThemeName {
  if (mode === "system") return systemPrefersDark() ? THEME_FOR.dark : THEME_FOR.light;
  return THEME_FOR[mode];
}

export function onSystemThemeChange(cb: () => void): () => void {
  const q = darkQuery();
  if (!q) return () => {};
  q.addEventListener("change", cb);
  return () => q.removeEventListener("change", cb);
}

export function applyTheme(t: ThemeName) {
  document.documentElement.dataset.theme = t;
}
