import { useEffect, useState } from "react";
import type { Api } from "@/api/client";
import type { RobotEntry, RobotSummary } from "@/api/types";
import { useApp } from "./app";

// The robot library is static data: each request is made once per session and shared.
let listCache: Promise<RobotSummary[]> | null = null;
const entryCache = new Map<string, Promise<RobotEntry>>();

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
  }, [api, ...deps]);
  return state;
}

export function useRobotList() {
  const { data, error } = useAsync(robotList, []);
  return { robots: data, error };
}

export function useRobotEntry(id: string | null | undefined) {
  const { data, error } = useAsync(id ? (api) => robotEntry(api, id) : null, [id]);
  return { entry: data, error };
}
