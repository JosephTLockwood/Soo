import type {
  DialogKind,
  Diagnostic,
  ExportRequest,
  ExportResult,
  Health,
  PackImportResult,
  PackKind,
  PackList,
  Progress,
  OrientationSuggestion,
  PartUpdate,
  RobotEntry,
  RobotList,
  SectionUpdate,
  SessionView,
  SettingsUpdate,
  SliceSettings,
  TorchEntry,
  WireSessionView,
} from "./types";
import { ViewHydrator } from "./view";

export const TOKEN_HEADER = "X-Arc3d-Token";
export const DEV_TOKEN = "dev";

/** Token from `?t=` in the page URL; the desktop shell always passes one. Dev falls back to "dev". */
export function readToken(search: string): string {
  const t = new URLSearchParams(search).get("t");
  return t && t.trim() ? t.trim() : DEV_TOKEN;
}

/** Every HTTP error from the back end, with the contract's optional payloads pulled out. */
export class ApiError extends Error {
  readonly status: number;
  readonly detail: string;
  readonly diagnostics: Diagnostic[];
  readonly reasons: string[];
  readonly body: unknown;

  constructor(status: number, detail: string, opts: { diagnostics?: Diagnostic[]; reasons?: string[]; body?: unknown } = {}) {
    super(detail);
    this.name = "ApiError";
    this.status = status;
    this.detail = detail;
    this.diagnostics = opts.diagnostics ?? [];
    this.reasons = opts.reasons ?? [];
    this.body = opts.body;
  }

  get isNotDesktop(): boolean {
    return this.status === 501;
  }
}

function isRecord(v: unknown): v is Record<string, unknown> {
  return typeof v === "object" && v !== null && !Array.isArray(v);
}

function asDiagnostics(v: unknown): Diagnostic[] | undefined {
  return Array.isArray(v) ? (v.filter(isRecord) as unknown as Diagnostic[]) : undefined;
}

function asStrings(v: unknown): string[] | undefined {
  return Array.isArray(v) ? v.map((x) => String(x)) : undefined;
}

/**
 * Normalise an error body. The contract says `{detail, diagnostics?}` / `{status:"blocked", reasons}`
 * / `{status:"errors", diagnostics}`; FastAPI's HTTPException nests a dict detail under `detail`,
 * and its own request validation returns `detail: [{loc, msg}]`. Accept all of them.
 */
export function parseErrorBody(status: number, body: unknown): ApiError {
  let detail = `HTTP ${status}`;
  let diagnostics: Diagnostic[] | undefined;
  let reasons: string[] | undefined;
  const layers: Record<string, unknown>[] = [];
  if (isRecord(body)) {
    layers.push(body);
    if (isRecord(body.detail)) layers.push(body.detail);
  }
  for (const l of layers) {
    diagnostics ??= asDiagnostics(l.diagnostics);
    reasons ??= asStrings(l.reasons);
    if (typeof l.detail === "string") detail = l.detail;
    else if (typeof l.message === "string" && detail.startsWith("HTTP")) detail = l.message;
  }
  if (isRecord(body) && Array.isArray(body.detail)) {
    // FastAPI request-validation errors
    const msgs = body.detail
      .filter(isRecord)
      .map((d) => `${Array.isArray(d.loc) ? d.loc.join(".") + ": " : ""}${String(d.msg ?? "")}`);
    if (msgs.length) detail = msgs.join("; ");
  } else if (typeof body === "string" && body.trim()) {
    detail = body.trim().slice(0, 300);
  }
  if (detail.startsWith("HTTP")) {
    if (status === 409 && reasons?.length) detail = "Production export blocked";
    else if (status === 422 && diagnostics?.length) detail = diagnostics[0].message;
    else if (status === 401) detail = "The back end rejected this session token";
    else if (status === 501) detail = "Not available outside the desktop app";
  }
  return new ApiError(status, detail, { diagnostics, reasons, body });
}

export type Method = "GET" | "POST" | "PUT" | "DELETE";

/** A dropped/opened part: next to the parts already on the plate, or a new plate. */
export type ModelMode = "add" | "replace";

/** A body sent as raw bytes (application/octet-stream) instead of JSON: pack uploads. */
export class RawBody {
  constructor(readonly bytes: ArrayBuffer) {}
}

export interface Transport {
  request<T>(method: Method, path: string, body?: unknown): Promise<T>;
  /** The bytes a view names by content hash (GET /api/buffers/{hash}). */
  buffer(hash: string): Promise<ArrayBuffer>;
}

export function createHttpTransport(token: string, fetchImpl: typeof fetch = (...a) => fetch(...a)): Transport {
  return {
    async request<T>(method: Method, path: string, body?: unknown): Promise<T> {
      const headers: Record<string, string> = { Accept: "application/json" };
      if (path !== "/api/health") headers[TOKEN_HEADER] = token;
      const raw = body instanceof RawBody;
      if (body !== undefined) headers["Content-Type"] = raw ? "application/octet-stream" : "application/json";
      let res: Response;
      try {
        const payload = body === undefined ? undefined : raw ? (body as RawBody).bytes : JSON.stringify(body);
        res = await fetchImpl(path, { method, headers, body: payload });
      } catch (e) {
        throw new ApiError(0, "Cannot reach the ARC3D back end", { body: String(e) });
      }
      const text = await res.text();
      let parsed: unknown = text;
      if (text) {
        try {
          parsed = JSON.parse(text);
        } catch {
          /* keep text */
        }
      }
      if (!res.ok) throw parseErrorBody(res.status, parsed);
      return (text ? parsed : {}) as T;
    },
    async buffer(hash: string): Promise<ArrayBuffer> {
      let res: Response;
      try {
        res = await fetchImpl(`/api/buffers/${encodeURIComponent(hash)}`, { method: "GET", headers: { [TOKEN_HEADER]: token } });
      } catch (e) {
        throw new ApiError(0, "Cannot reach the ARC3D back end", { body: String(e) });
      }
      if (!res.ok) throw parseErrorBody(res.status, await res.json().catch(() => null));
      return res.arrayBuffer();
    },
  };
}

export function createApi(t: Transport) {
  const hydrator = new ViewHydrator((hash) => t.buffer(hash));
  /**
   * A request that answers with the session. Its large parts come as buffers named by hash,
   * fetched only when not held already (api/view.ts). The back end keeps the buffers of the last
   * two views it sent: one that is gone (404) means this response has been overtaken twice, so
   * the session as it is now is asked for instead.
   */
  const view = async (method: Method, path: string, body?: unknown): Promise<SessionView> => {
    const wire = await t.request<WireSessionView>(method, path, body);
    try {
      return await hydrator.hydrate(wire);
    } catch (e) {
      if (!(e instanceof ApiError && e.status === 404)) throw e;
      return hydrator.hydrate(await t.request<WireSessionView>("GET", "/api/session"));
    }
  };
  return {
    health: () => t.request<Health>("GET", "/api/health"),
    session: () => view("GET", "/api/session"),
    progress: () => t.request<Progress>("GET", "/api/progress"),
    /** per-user UI preferences, kept in the back end's settings file (lib/prefs.ts) */
    prefs: () => t.request<{ prefs: Record<string, string> }>("GET", "/api/prefs"),
    savePrefs: (prefs: Record<string, string | null>) => t.request<{ prefs: Record<string, string> }>("PUT", "/api/prefs", { prefs }),
    openConfig: (path: string) => view("POST", "/api/config/open", { path }),
    putSection: (name: string, update: SectionUpdate) =>
      view("PUT", `/api/config/sections/${encodeURIComponent(name)}`, update),
    putSettings: (update: SettingsUpdate) => view("PUT", "/api/config/settings", update),
    saveConfig: (path?: string) => view("POST", "/api/config/save", path ? { path } : {}),
    configToml: () => t.request<{ text: string }>("GET", "/api/config/toml"),
    openProgram: (path: string) => view("POST", "/api/program/open", { path }),
    programText: (name: string, text: string) => view("POST", "/api/program/text", { name, text }),
    /** the robot planning of a program imported with analyse "later" (the session, fully analysed) */
    analyse: () => view("POST", "/api/program/analyse"),
    exportKrl: (req: ExportRequest) => t.request<ExportResult>("POST", "/api/export", req),
    dialog: (kind: DialogKind) => t.request<{ path: string | null }>("POST", "/api/dialog", { kind }),
    reveal: (path: string) => t.request<Record<string, never>>("POST", "/api/reveal", { path }),
    robots: () => t.request<RobotList>("GET", "/api/robots"),
    examples: () => t.request<{ examples: { name: string; title: string }[] }>("GET", "/api/examples"),
    example: (name: string) => t.request<{ name: string; text: string }>("GET", `/api/examples/${encodeURIComponent(name)}`),
    robot: (id: string) => t.request<RobotEntry>("GET", `/api/robots/${encodeURIComponent(id)}`),
    torches: () => t.request<{ torches: TorchEntry[] }>("GET", "/api/torches"),
    packs: () => t.request<PackList>("GET", "/api/packs"),
    /** desktop: a path from the "open_pack" dialog */
    importPackPath: (path: string, replace = false) => t.request<PackImportResult>("POST", "/api/packs/import", { path, replace }),
    /** browser: the file's bytes */
    importPackBytes: (name: string, bytes: ArrayBuffer, replace = false) =>
      t.request<PackImportResult>(
        "POST",
        `/api/packs/import?name=${encodeURIComponent(name)}${replace ? "&replace=true" : ""}`,
        new RawBody(bytes),
      ),
    removePack: (kind: PackKind, id: string) =>
      t.request<Record<string, never>>("DELETE", `/api/packs/${kind}/${encodeURIComponent(id)}`),
    applyCellPack: (id: string) => view("POST", "/api/cell/apply-pack", { id }),
    /** desktop: a STEP/STL path from the "open_gcode" dialog. Answers once the part is sliced
     * (analyse "later"): the program is pending until analyse(). */
    importModelPath: (path: string, mode: ModelMode) =>
      view("POST", "/api/model/import", { path, mode, analyse: "later" }),
    /** drag and drop / browser: the file's bytes (also analyse "later") */
    importModelBytes: (name: string, bytes: ArrayBuffer, mode: ModelMode) =>
      view("POST", `/api/model/import?name=${encodeURIComponent(name)}&mode=${mode}&analyse=later`, new RawBody(bytes)),
    putSliceSettings: (update: Partial<SliceSettings>) => view("PUT", "/api/plate/settings", update),
    putPart: (id: string, update: PartUpdate) => view("PUT", `/api/plate/parts/${encodeURIComponent(id)}`, update),
    suggestOrientation: (id: string) =>
      t.request<OrientationSuggestion>("POST", `/api/plate/parts/${encodeURIComponent(id)}/suggest-orientation`),
    removePart: (id: string) => view("DELETE", `/api/plate/parts/${encodeURIComponent(id)}`),
  };
}

export type Api = ReturnType<typeof createApi>;
