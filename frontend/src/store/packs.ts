// Importing / removing packs (docs/PACKS.md): the desktop app sends the path from the
// "open_pack" dialog, the browser sends the file's bytes. The back end validates everything;
// its reasons are shown as a list.
import { ApiError } from "@/api/client";
import type { PackImportResult, PackKind, PackSummary } from "@/api/types";
import { requestSession, nativeDialog, pickLocalFile, useApp } from "./app";
import { invalidateLibrary } from "./robotLibrary";

export const PACK_ACCEPT = ".soopack";

export type ImportOutcome =
  | { state: "done"; result: PackImportResult }
  | { state: "cancelled" }
  /** a different pack with this id is already imported: `replace()` overwrites it */
  | {
      state: "exists";
      detail: string;
      existing: PackSummary;
      incoming: { name: string; source: string; created: string };
      replace: () => Promise<ImportOutcome>;
    }
  | { state: "invalid"; detail: string; reasons: string[] };

function api() {
  const a = useApp.getState().api;
  if (!a) throw new Error("API not initialised");
  return a;
}

async function refresh(kind: PackKind, id: string) {
  invalidateLibrary(kind === "robot" ? id : undefined);
  try {
    await requestSession(() => api().session()); // mesh URLs in the program view may have changed
  } catch {
    /* the next action refreshes it */
  }
}

async function send(source: { path: string } | { name: string; bytes: ArrayBuffer }, replace: boolean): Promise<ImportOutcome> {
  try {
    const result =
      "path" in source ? await api().importPackPath(source.path, replace) : await api().importPackBytes(source.name, source.bytes, replace);
    await refresh(result.kind, result.id);
    return { state: "done", result };
  } catch (e) {
    if (e instanceof ApiError) {
      const body = (e.body ?? {}) as Record<string, unknown>;
      if (e.status === 409 && body.status === "exists")
        return {
          state: "exists",
          detail: e.detail,
          existing: body.existing as PackSummary,
          incoming: body.incoming as { name: string; source: string; created: string },
          replace: () => send(source, true),
        };
      return { state: "invalid", detail: e.status === 422 ? "The pack was rejected" : e.detail, reasons: e.reasons.length ? e.reasons : [e.detail] };
    }
    return { state: "invalid", detail: "The pack could not be imported", reasons: [e instanceof Error ? e.message : String(e)] };
  }
}

/** Ask for a .soopack and import it (not applied to the config: the caller decides). */
export async function importPack(): Promise<ImportOutcome> {
  try {
    const r = await nativeDialog("open_pack");
    if (r === "unsupported") {
      const f = await pickLocalFile(PACK_ACCEPT);
      if (!f) return { state: "cancelled" };
      return await send({ name: f.name, bytes: await f.arrayBuffer() }, false);
    }
    if (!r) return { state: "cancelled" };
    return await send({ path: r }, false);
  } catch (e) {
    return { state: "invalid", detail: "The file dialog failed", reasons: [e instanceof Error ? e.message : String(e)] };
  }
}

/** Remove an imported pack; the reason when the back end refuses (e.g. the config uses it). */
export async function removePack(kind: PackKind, id: string): Promise<string | null> {
  try {
    await api().removePack(kind, id);
    await refresh(kind, id);
    return null;
  } catch (e) {
    return e instanceof Error ? e.message : String(e);
  }
}

export const KIND_LABEL: Record<PackKind, string> = { robot: "robot", torch: "torch", cell: "cell" };
