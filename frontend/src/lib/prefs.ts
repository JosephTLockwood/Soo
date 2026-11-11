/** Per-user UI preferences: theme, panel height, open sidebar groups, last export folder.
 *
 *  The back end keeps them in the user's settings file. The browser's localStorage alone is
 *  not enough: Soo.exe serves the UI on a new port every launch, which is a new origin, so
 *  its storage starts empty each time. localStorage is still written, as the first guess
 *  before the back end has answered (the same origin in the dev server and in --browser). */

type Save = (prefs: Record<string, string | null>) => Promise<unknown>;

const cache = new Map<string, string>();
let save: Save | null = null;

export function getPref(key: string): string | null {
  const v = cache.get(key);
  if (v !== undefined) return v;
  try {
    return localStorage.getItem(key);
  } catch {
    return null;
  }
}

export function setPref(key: string, value: string): void {
  cache.set(key, value);
  try {
    localStorage.setItem(key, value);
  } catch {
    /* private mode */
  }
  void save?.({ [key]: value }).catch(() => {
    /* a convenience: never an error for the user */
  });
}

/** Read the stored preferences (at start, before the UI that uses them is shown). */
export async function loadPrefs(api: { prefs: () => Promise<{ prefs: Record<string, string> }>; savePrefs: Save }): Promise<void> {
  save = api.savePrefs;
  try {
    const { prefs } = await api.prefs();
    for (const [k, v] of Object.entries(prefs ?? {})) if (typeof v === "string") cache.set(k, v);
  } catch {
    /* an older back end: localStorage only */
  }
}

/** Tests: forget everything. */
export function resetPrefs(): void {
  cache.clear();
  save = null;
}
