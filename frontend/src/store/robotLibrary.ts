import { useEffect, useState } from "react";
import { create } from "zustand";
import type { Api } from "@/api/client";
import type { RobotEntry, RobotSummary, TorchEntry } from "@/api/types";
import { forgetMeshes } from "@/components/viewport/meshParts";
import { useApp } from "./app";

// The robot library is static data, except for imported packs: each request is made once and
// shared until a pack is imported or removed (invalidateLibrary), which also bumps `rev` so
// mounted lists fetch again.
let listCache: Promise<RobotSummary[]> | null = null;
let torchCache: Promise<TorchEntry[]> | null = null;
const entryCache = new Map<string, Promise<RobotEntry>>();

export const useLibraryRev = create<{ rev: number }>(() => ({ rev: 0 }));

/** After a pack import / removal: drop cached lists, entries and the meshes of `robotId`. */
export function invalidateLibrary(robotId?: string) {
  listCache = null;
  torchCache = null;
  if (robotId) {
    entryCache.delete(robotId);
    forgetMeshes(`/robot-assets/${robotId}/`);
  } else entryCache.clear();
  useLibraryRev.setState((s) => ({ rev: s.rev + 1 }));
}

export function robotList(api: Api): Promise<RobotSummary[]> {
  listCache ??= api.robots().then(
    (r) => r.robots,
    (e) => {
      listCache = null; // retry next time
      throw e;
    },
  );
  return listCache;
}

export function torchList(api: Api): Promise<TorchEntry[]> {
  torchCache ??= api.torches().then(
    (r) => r.torches,
    (e) => {
      torchCache = null;
      throw e;
    },
  );
  return torchCache;
}

export function robotEntry(api: Api, id: string): Promise<RobotEntry> {
  let p = entryCache.get(id);
  if (!p) {
    p = api.robot(id);
    p.catch(() => entryCache.delete(id));
    entryCache.set(id, p);
  }
  return p;
}

function useAsync<T>(make: ((api: Api) => Promise<T>) | null, deps: unknown[]): { data: T | null; error: string | null } {
  const api = useApp((s) => s.api);
  const rev = useLibraryRev((s) => s.rev);
  const [state, setState] = useState<{ data: T | null; error: string | null }>({ data: null, error: null });
  useEffect(() => {
    if (!api || !make) {
      setState({ data: null, error: null });
      return;
    }
    let live = true;
    make(api).then(
      (data) => live && setState({ data, error: null }),
      (e) => live && setState({ data: null, error: e instanceof Error ? e.message : String(e) }),
    );
    return () => {
      live = false;
    };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [api, rev, ...deps]);
  return state;
}

export function useRobotList() {
  const { data, error } = useAsync(robotList, []);
  return { robots: data, error };
}

export function useTorchList() {
  const { data, error } = useAsync(torchList, []);
  return { torches: data, error };
}

export function useRobotEntry(id: string | null | undefined) {
  const { data, error } = useAsync(id ? (api) => robotEntry(api, id) : null, [id]);
  return { entry: data, error };
}
