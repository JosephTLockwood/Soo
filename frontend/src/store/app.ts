import { create } from "zustand";
import { ApiError, type Api, type ModelMode } from "@/api/client";
import type { Diagnostic, DialogKind, OrientationSuggestion, PartUpdate, ProgramView, Progress, SectionUpdate, SessionView, SettingsUpdate, SliceSettings } from "@/api/types";
import { effectiveLayers, movesByLine } from "@/lib/geometry";
import { buildTraceIndex, type TraceIndex } from "@/lib/trace";
import { buildRobotIndex, type RobotIndex } from "@/lib/robot";
import { resetPlayback } from "./playback";
import { getPref, loadPrefs, setPref } from "@/lib/prefs";
import { applyTheme, isThemeMode, onSystemThemeChange, resolveTheme, type ThemeMode, type ThemeName } from "@/theme";

export type Tab = "problems" | "gcode" | "krl" | "checks" | "joints";
export type CameraPreset = "iso" | "top" | "front" | "fit" | "cell";
export type SelectOrigin = "viewport" | "gcode" | "krl" | "problems" | "playback";

export interface Toast {
  id: number;
  kind: "error" | "info" | "success";
  title: string;
  detail?: string;
  /** a button on the toast (it closes the toast) */
  action?: { label: string; run: () => void };
}

export interface PathPrompt {
  title: string;
  description: string;
  label: string;
  placeholder: string;
  initial: string;
  confirm: string;
  resolve: (v: string | null) => void;
}

/** Opening a part while parts are on the plate: add it to them, or start over with it. */
export interface PlateChoice {
  name: string;
  resolve: (v: ModelMode | null) => void;
}

export interface ViewState {
  layerMax: number | null;
  layerOnly: boolean;
  showTravel: boolean;
  showRapids: boolean;
  showEvents: boolean;
  showVolume: boolean;
  /** perspective by default; orthographic is a view option */
  ortho: boolean;
  /** Path only (false) or Path + robot (true) */
  showRobot: boolean;
  /** with the robot shown, beads not yet deposited at the playback position */
  ahead: "faint" | "hidden";
  /** short ticks along the tool axis on weld moves that have one (TX TY TZ) */
  showToolAxis: boolean;
  /** weld moves coloured by the slicer's overhang instead of the weld colour */
  heatMap: boolean;
}

interface Selection {
  line: number | null;
  /** The specific move clicked in 3D, if any (a line can produce several moves). */
  moveId: number | null;
  origin: SelectOrigin | null;
  /** bumps on every select, so viewers re-scroll even when the line is unchanged */
  seq: number;
}

interface AppState {
  api: Api | null;
  desktop: boolean;
  version: string;
  boot: "loading" | "ready" | "offline" | "unauthorized";
  bootError: string | null;
  session: SessionView | null;
  busy: string | null;
  /** the back end's progress on the busy job, polled while busy (null before the first answer) */
  progress: Progress | null;
  tab: Tab;
  selection: Selection;
  view: ViewState;
  camera: { preset: CameraPreset; seq: number };
  /** what the user picked (System / Light / Dark) and the look it resolves to */
  themeMode: ThemeMode;
  theme: ThemeName;
  toasts: Toast[];
  exportOpen: boolean;
  pathPrompt: PathPrompt | null;
  plateChoice: PlateChoice | null;
  settingsErrors: Diagnostic[];
}

const initialView: ViewState = {
  layerMax: null,
  layerOnly: false,
  showTravel: true,
  showRapids: true,
  showEvents: true,
  showVolume: true,
  ortho: false,
  showRobot: true,
  ahead: "faint",
  showToolAxis: true,
  heatMap: false,
};

function readThemeMode(): ThemeMode {
  // ?theme= wins (screenshots): light | dark | system, or a theme name
  const q = new URLSearchParams(window.location.search).get("theme");
  if (isThemeMode(q)) return q;
  if (q === "blueprint") return "light";
  if (q === "graphite") return "dark";
  const v = getPref("arc3d.themeMode");
  return isThemeMode(v) ? v : "system";
}

const startMode = readThemeMode();

export const useApp = create<AppState>(() => ({
  api: null,
  desktop: false,
  version: "",
  boot: "loading",
  bootError: null,
  session: null,
  busy: null,
  progress: null,
  tab: "problems",
  selection: { line: null, moveId: null, origin: null, seq: 0 },
  view: initialView,
  camera: { preset: "iso", seq: 0 },
  themeMode: startMode,
  theme: resolveTheme(startMode),
  toasts: [],
  exportOpen: false,
  pathPrompt: null,
  plateChoice: null,
  settingsErrors: [],
}));

const get = useApp.getState;
const set = useApp.setState;

function api(): Api {
  const a = get().api;
  if (!a) throw new Error("API not initialised");
  return a;
}

let toastSeq = 0;
export function toast(kind: Toast["kind"], title: string, detail?: string, action?: Toast["action"]) {
  const id = ++toastSeq;
  set((s) => ({ toasts: [...s.toasts.slice(-3), { id, kind, title, detail, action }] }));
  setTimeout(() => dismissToast(id), action ? 15000 : kind === "error" ? 9000 : 4500);
}
export function dismissToast(id: number) {
  set((s) => ({ toasts: s.toasts.filter((t) => t.id !== id) }));
}

function reportError(e: unknown, what: string) {
  if (e instanceof ApiError) {
    if (e.status === 401) {
      set({ boot: "unauthorized", bootError: e.detail });
      return;
    }
    toast("error", what, e.detail);
  } else toast("error", what, String(e));
}

function programKey(p: ProgramView | null | undefined) {
  return p ? `${p.name}|${p.sha256}` : "";
}

/** Replace the session. Selection and layer filter reset when the program itself changed; the
 * camera only when a different file opened (re-slicing after a plate edit keeps the view). */
export function applySession(s: SessionView) {
  const prev = get().session;
  const changed = programKey(prev?.program) !== programKey(s.program);
  const reframe = !prev?.program || prev.program.name !== s.program?.name;
  // A pending program (robot planning not run yet) is not ok, but has not failed: Problems opens
  // when its analysis is done and has errors.
  const pending = s.program?.analysis === "pending";
  const analysed = !pending && (changed || prev?.program?.analysis === "pending");
  set({
    session: s,
    ...(analysed && s.program && !s.program.ok ? { tab: "problems" as Tab } : {}),
    ...(changed
      ? {
          selection: { line: null, moveId: null, origin: null, seq: get().selection.seq + 1 },
          view: { ...get().view, layerMax: null, layerOnly: false },
          ...(reframe ? { camera: { preset: "iso" as CameraPreset, seq: get().camera.seq + 1 } } : {}),
        }
      : {}),
  });
  if (changed) resetPlayback();
}

// Every response is the whole session. Requests can overlap (an edit while a file is still being
// analysed) and their responses can arrive out of order, so a response older than the last one
// applied would put the screen back to an earlier state: it is dropped.
let sessionTicket = 0;
let appliedTicket = 0;

/** Run a request that returns the session and apply it, unless a newer one was applied meanwhile. */
export async function requestSession(fn: () => Promise<SessionView>): Promise<SessionView> {
  const ticket = ++sessionTicket;
  const s = await fn();
  if (ticket > appliedTicket) {
    appliedTicket = ticket;
    applySession(s);
  }
  return get().session ?? s;
}

const PROGRESS_POLL_MS = 400;

/** Ask the back end how far the busy job is, until it is no longer busy. Returns the stop function. */
function pollProgress(a: Api): () => void {
  let stopped = false;
  let timer: ReturnType<typeof setTimeout>;
  const tick = async () => {
    try {
      const p = await a.progress();
      if (!stopped && p.active) set({ progress: p });
    } catch {
      /* a missed poll is fine: the next one tries again */
    }
    if (!stopped) timer = setTimeout(tick, PROGRESS_POLL_MS);
  };
  timer = setTimeout(tick, PROGRESS_POLL_MS);
  return () => {
    stopped = true;
    clearTimeout(timer);
  };
}

// Busy jobs can overlap: Apply on the orientation hint re-slices while the robot planning it
// cancels is still on its way back. The newest running one is shown; busy clears with the last.
let busyJobs: { id: number; label: string }[] = [];
let busySeq = 0;
let stopPolling: (() => void) | null = null;

async function withBusy<T>(label: string, fn: () => Promise<T>): Promise<T> {
  const id = ++busySeq;
  busyJobs.push({ id, label });
  set({ busy: label, progress: null });
  if (!stopPolling) {
    const a = get().api;
    stopPolling = a ? pollProgress(a) : () => {};
  }
  try {
    return await fn();
  } finally {
    busyJobs = busyJobs.filter((j) => j.id !== id);
    const newest = busyJobs[busyJobs.length - 1];
    if (newest) set({ busy: newest.label });
    else {
      stopPolling?.();
      stopPolling = null;
      set({ busy: null, progress: null });
    }
  }
}

export async function boot(a: Api) {
  set({ api: a, boot: "loading", bootError: null });
  try {
    const h = await a.health();
    set({ desktop: !!h.desktop, version: h.version });
    // The stored preferences, before the UI that reads them is shown; the theme may differ from
    // the first guess made before the back end answered.
    await loadPrefs(a);
    const mode = readThemeMode();
    if (mode !== get().themeMode) {
      const theme = resolveTheme(mode);
      applyTheme(theme);
      set({ themeMode: mode, theme });
    }
    await requestSession(() => a.session());
    set({ boot: "ready" });
  } catch (e) {
    if (e instanceof ApiError && e.status === 401) set({ boot: "unauthorized", bootError: e.detail });
    else set({ boot: "offline", bootError: e instanceof Error ? e.message : String(e) });
  }
}

/** Native dialog; null when cancelled, "unsupported" in browser mode (501). */
export async function nativeDialog(kind: DialogKind): Promise<string | null | "unsupported"> {
  if (!get().desktop) return "unsupported";
  try {
    return (await api().dialog(kind)).path;
  } catch (e) {
    if (e instanceof ApiError && e.status === 501) {
      set({ desktop: false });
      return "unsupported";
    }
    throw e;
  }
}

export function pickLocalFile(accept: string): Promise<File | null> {
  return new Promise((resolve) => {
    const input = document.createElement("input");
    input.type = "file";
    input.accept = accept;
    input.style.display = "none";
    let settled = false;
    const done = (f: File | null) => {
      if (settled) return;
      settled = true;
      input.remove();
      resolve(f);
    };
    input.addEventListener("change", () => done(input.files?.[0] ?? null));
    input.addEventListener("cancel", () => done(null));
    document.body.appendChild(input);
    input.click();
  });
}

export function promptPath(p: Omit<PathPrompt, "resolve">): Promise<string | null> {
  return new Promise((resolve) => {
    set({
      pathPrompt: {
        ...p,
        resolve: (v) => {
          set({ pathPrompt: null });
          resolve(v);
        },
      },
    });
  });
}

export const GCODE_ACCEPT = ".gcode,.nc,.txt,.ngc,.tap,.cnc";
export const MODEL_ACCEPT = ".step,.stp,.stl";
const MAX_MODEL_BYTES = 200 * 1024 * 1024;

/** STEP/STP/STL: a part to slice, not G-code. */
export function isModelName(name: string): boolean {
  return /\.(step|stp|stl)$/i.test(name);
}

function fileName(path: string): string {
  return path.split(/[\\/]/).pop() ?? path;
}

function askPlateChoice(name: string): Promise<ModelMode | null> {
  return new Promise((resolve) => {
    set({
      plateChoice: {
        name,
        resolve: (v) => {
          set({ plateChoice: null });
          resolve(v);
        },
      },
    });
  });
}

/** add/replace for a part being opened: asks only when there are parts it could join. */
async function modelMode(name: string): Promise<ModelMode | null> {
  return get().session?.plate ? askPlateChoice(name) : "replace";
}

function slicedToast(s: SessionView, name: string) {
  const st = s.plate?.stats;
  if (!st) return;
  const warnings = (s.program?.diagnostics ?? []).filter((d) => d.stage === "slice" && d.severity === "warning").length;
  toast(
    warnings ? "info" : "success",
    `Sliced ${name}`,
    `${st.layers} layers · ${st.beads} beads · ${(st.weld_length_mm / 1000).toFixed(1)} m of weld` +
      (warnings ? ` · ${warnings} slicer warning${warnings > 1 ? "s" : ""} in Problems` : ""),
  );
}

const mm2 = (v: number | undefined) => `${Math.round(v ?? 0).toLocaleString()} mm²`;

/**
 * After a part is loaded: if Suggest orientation ranks another up axis / turn first (it keeps the
 * current one on a tie, and ranks orientations that fit the work volume first), offer it. CAD
 * often saves parts Y-up, so a part can arrive lying on its side. The robot planning waits for
 * this (it is minutes on a big part, for an orientation the user may be about to change); a
 * failure only means no hint.
 */
async function offerOrientation(s: SessionView) {
  const part = s.plate?.parts[s.plate.parts.length - 1];
  if (!part) return;
  let result: OrientationSuggestion;
  try {
    result = await withBusy("Scoring orientations…", () => api().suggestOrientation(part.id));
  } catch {
    return;
  }
  const best = result.candidates[0];
  const now = result.candidates.find((c) => c.current);
  if (!best || best.current || best.error || !now || now.error) return;
  const turn = best.rotate_deg ? `, turned ${best.rotate_deg}°` : "";
  const why =
    (best.unsupported_mm2 ?? 0) < (now.unsupported_mm2 ?? 0)
      ? `${mm2(best.unsupported_mm2)} overhanging instead of ${mm2(now.unsupported_mm2)}`
      : now.fits === false && best.fits
        ? "it fits the work volume this way"
        : `${best.layers} layers instead of ${now.layers}`;
  toast("info", `Stand ${part.name} ${best.up} up${turn}?`, `Suggest orientation ranks it first: ${why}. CAD files are often saved Y-up.`, {
    label: "Apply",
    run: () => void putPart(part.id, { up: best.up, rotate_deg: best.rotate_deg }),
  });
}

export async function loadModelFile(file: File, mode: ModelMode) {
  if (file.size > MAX_MODEL_BYTES) {
    toast("error", "File too large", `${file.name} is ${(file.size / 1e6).toFixed(0)} MB; the limit is 200 MB`);
    return;
  }
  try {
    // busy (and the loader) from the moment of the drop: reading a big file takes time too
    const s = await withBusy(`Slicing ${file.name}…`, async () => {
      const bytes = await file.arrayBuffer();
      return requestSession(() => api().importModelBytes(file.name, bytes, mode));
    });
    await afterImport(s, file.name);
  } catch (e) {
    reportError(e, `Could not slice ${file.name}`);
  }
}

/** A part was imported (sliced, robot planning pending): the hint first, then the planning. */
async function afterImport(s: SessionView, name: string) {
  slicedToast(s, name);
  await offerOrientation(s);
  await analyseProgram();
}

/**
 * The robot planning of a program the import left pending. Apply on the hint (or any other edit)
 * re-slices meanwhile: the back end then stops this planning and answers with the new program's
 * pending view, which the edit's own response replaces with its full one.
 */
export async function analyseProgram() {
  if (get().session?.program?.analysis !== "pending") return;
  try {
    await withBusy("Planning the robot…", () => requestSession(() => api().analyse()));
  } catch (e) {
    reportError(e, "Could not plan the robot");
  }
}

/** A file dropped on the window: on the "add" or "replace" target of the drop overlay. */
export async function dropFile(file: File, zone: ModelMode) {
  if (isModelName(file.name)) return loadModelFile(file, zone);
  if (zone === "add") {
    toast("error", `${file.name} can't be added to the plate`, "Only STEP and STL parts can be added. Drop G-code on Replace to open it instead.");
    return;
  }
  return loadProgramFile(file);
}

async function plateEdit(fn: () => Promise<SessionView>) {
  try {
    await withBusy("Slicing…", () => requestSession(fn));
  } catch (e) {
    reportError(e, "Could not re-slice");
  }
}

export const putSliceSettings = (update: Partial<SliceSettings>) => plateEdit(() => api().putSliceSettings(update));
export const putPart = (id: string, update: PartUpdate) => plateEdit(() => api().putPart(id, update));
export const removePart = (id: string) => plateEdit(() => api().removePart(id));

/** Ranked up axis / turn candidates for a part; nothing is applied (that is putPart). */
export async function suggestOrientation(id: string): Promise<OrientationSuggestion | null> {
  try {
    return await withBusy("Scoring orientations…", () => api().suggestOrientation(id));
  } catch (e) {
    reportError(e, "Could not score orientations");
    return null;
  }
}

/** Add a part next to the ones on the plate (file dialog). */
export async function addPart() {
  try {
    const r = await nativeDialog("open_gcode");
    if (r === "unsupported") {
      const f = await pickLocalFile(MODEL_ACCEPT);
      if (f) await loadModelFile(f, "add");
      return;
    }
    if (!r) return;
    if (!isModelName(r)) {
      toast("error", "Not a part file", "Only STEP (.step, .stp) and STL parts can be added to the plate.");
      return;
    }
    await openModelPath(r, "add");
  } catch (e) {
    reportError(e, "Could not add the part");
  }
}

async function openModelPath(path: string, mode: ModelMode) {
  const name = fileName(path);
  const s = await withBusy(`Slicing ${name}…`, () => requestSession(() => api().importModelPath(path, mode)));
  await afterImport(s, name);
}

export async function loadProgramText(name: string, text: string) {
  try {
    await withBusy(`Analysing ${name}…`, () => requestSession(() => api().programText(name, text)));
  } catch (e) {
    reportError(e, `Could not load ${name}`);
  }
}

/** The example programs the back end ships (empty if it has none or can't be reached). */
export async function listExamples(): Promise<{ name: string; title: string }[]> {
  try {
    return (await api().examples()).examples;
  } catch {
    return [];
  }
}

/** One of the example programs shipped with the back end (the start screen's samples). */
export async function loadExample(name: string) {
  try {
    const ex = await api().example(name);
    await loadProgramText(ex.name, ex.text);
  } catch (e) {
    reportError(e, `Could not load ${name}`);
  }
}

export async function loadProgramFile(file: File) {
  if (file.size > 200 * 1024 * 1024) {
    toast("error", "File too large", `${file.name} is ${(file.size / 1e6).toFixed(0)} MB`);
    return;
  }
  const text = await file.text();
  if (text.includes("\u0000")) {
    toast("error", `${file.name} is not a text file`, "G-code must be plain text (.gcode, .nc, .txt)");
    return;
  }
  await loadProgramText(file.name, text);
}

/** Open G-code or a part (STEP/STL, sliced). With parts on the plate, a part asks add or replace. */
export async function openProgram() {
  try {
    const r = await nativeDialog("open_gcode");
    if (r === "unsupported") {
      const f = await pickLocalFile(`${GCODE_ACCEPT},${MODEL_ACCEPT}`);
      if (!f) return;
      if (!isModelName(f.name)) return loadProgramFile(f);
      const mode = await modelMode(f.name);
      if (mode) await loadModelFile(f, mode);
      return;
    }
    if (!r) return;
    if (isModelName(r)) {
      const mode = await modelMode(fileName(r));
      if (mode) await openModelPath(r, mode);
      return;
    }
    await withBusy("Opening G-code…", () => requestSession(() => api().openProgram(r)));
  } catch (e) {
    reportError(e, "Could not open the file");
  }
}

export async function openConfig() {
  try {
    let path = await nativeDialog("open_config");
    if (path === "unsupported")
      path = await promptPath({
        title: "Open config",
        description: "File dialogs need the desktop app. Enter the full path of a .toml config on this computer.",
        label: "Config file path",
        placeholder: "C:\\ARC3D\\config\\cell.toml",
        initial: get().session?.config.path ?? "",
        confirm: "Open",
      });
    if (!path) return;
    const p = path;
    await withBusy("Opening config…", () => requestSession(() => api().openConfig(p)));
    toast("info", "Config opened", p);
  } catch (e) {
    reportError(e, "Could not open config");
  }
}

export async function saveConfig(saveAs = false) {
  const cfg = get().session?.config;
  try {
    let path: string | null | undefined = undefined;
    if (saveAs || !cfg?.path) {
      const r = await nativeDialog("save_config");
      path =
        r === "unsupported"
          ? await promptPath({
              title: "Save config as",
              description: "File dialogs need the desktop app. Enter the full path to write the .toml config to.",
              label: "Save to",
              placeholder: "C:\\ARC3D\\config\\cell.toml",
              initial: cfg?.path ?? "",
              confirm: "Save",
            })
          : r;
      if (!path) return;
    }
    const s = await withBusy("Saving config…", () => requestSession(() => api().saveConfig(path ?? undefined)));
    toast("success", "Config saved", s.config.path ?? undefined);
  } catch (e) {
    reportError(e, "Could not save config");
  }
}

export type PutResult = { ok: true } | { ok: false; diagnostics: Diagnostic[]; detail: string };

export async function putSection(name: string, update: SectionUpdate): Promise<PutResult> {
  try {
    await requestSession(() => api().putSection(name, update));
    return { ok: true };
  } catch (e) {
    if (e instanceof ApiError && (e.status === 422 || e.status === 400)) {
      const diagnostics = e.diagnostics.length
        ? e.diagnostics
        : [{ severity: "error" as const, code: "INVALID", message: e.detail, line: null, text: null, stage: "config" as const }];
      return { ok: false, diagnostics, detail: e.detail };
    }
    reportError(e, `Could not update [${name}]`);
    return { ok: false, diagnostics: [], detail: e instanceof Error ? e.message : String(e) };
  }
}

export async function putSettings(update: SettingsUpdate) {
  try {
    await requestSession(() => api().putSettings(update));
    set({ settingsErrors: [] });
  } catch (e) {
    if (e instanceof ApiError && e.status === 422) {
      set({
        settingsErrors: e.diagnostics.length
          ? e.diagnostics
          : [{ severity: "error", code: "INVALID", message: e.detail, line: null, text: null, stage: "config" }],
      });
    } else reportError(e, "Could not update settings");
  }
}

export function select(line: number | null, origin: SelectOrigin, moveId: number | null = null) {
  set((s) => ({ selection: { line, moveId, origin, seq: s.selection.seq + 1 } }));
}

export function setTab(tab: Tab) {
  set({ tab });
}

export function setView(patch: Partial<ViewState>) {
  set((s) => ({ view: { ...s.view, ...patch } }));
}

export function cameraPreset(preset: CameraPreset) {
  set((s) => ({ camera: { preset, seq: s.camera.seq + 1 } }));
}

export function setThemeMode(mode: ThemeMode) {
  const theme = resolveTheme(mode);
  applyTheme(theme);
  setPref("arc3d.themeMode", mode);
  set({ themeMode: mode, theme });
}

/** Re-resolve "system" when the OS switches between light and dark. */
export function watchSystemTheme(): () => void {
  return onSystemThemeChange(() => {
    const { themeMode } = get();
    if (themeMode !== "system") return;
    const theme = resolveTheme("system");
    applyTheme(theme);
    set({ theme });
  });
}

export function setExportOpen(open: boolean) {
  set({ exportOpen: open });
}

// ---- derived data, cached per program object

export interface Derived {
  eff: Int32Array;
  byLine: Map<number, number[]>;
  trace: TraceIndex;
  diagByLine: Map<number, Diagnostic[]>;
  lines: string[];
  robot: RobotIndex;
}

const derivedCache = new WeakMap<ProgramView, Derived>();

export function derive(p: ProgramView): Derived {
  let d = derivedCache.get(p);
  if (!d) {
    const diagByLine = new Map<number, Diagnostic[]>();
    for (const g of p.diagnostics) {
      if (g.line == null) continue;
      const l = diagByLine.get(g.line);
      if (l) l.push(g);
      else diagByLine.set(g.line, [g]);
    }
    // same line breaks as the back end (CR LF, CR or LF), so line numbers match
    const lines = p.text.split(/\r\n|\r|\n/);
    if (lines.length > 1 && lines[lines.length - 1] === "") lines.pop();
    d = {
      eff: effectiveLayers(p.moves),
      byLine: movesByLine(p.moves),
      trace: buildTraceIndex(p.krl?.trace),
      diagByLine,
      lines,
      robot: buildRobotIndex(p.moves, p.robot),
    };
    derivedCache.set(p, d);
  }
  return d;
}

export function useProgram() {
  return useApp((s) => s.session?.program ?? null);
}
