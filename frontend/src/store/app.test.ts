// @vitest-environment jsdom
import { describe, expect, it, vi } from "vitest";
import type { Api } from "@/api/client";
import type { SessionView } from "@/api/types";
import { loadModelFile, requestSession, useApp } from "./app";

function session(tag: string): SessionView {
  return { config: { path: tag } } as unknown as SessionView;
}

function deferred<T>() {
  let resolve!: (v: T) => void;
  const promise = new Promise<T>((r) => (resolve = r));
  return { promise, resolve };
}

describe("requestSession", () => {
  it("drops a response that arrives after a newer one was applied", async () => {
    const slow = deferred<SessionView>();
    const fast = deferred<SessionView>();
    const first = requestSession(() => slow.promise); // e.g. a big file still being analysed
    const second = requestSession(() => fast.promise); // then an edit
    fast.resolve(session("newer"));
    await second;
    expect(useApp.getState().session?.config.path).toBe("newer");
    slow.resolve(session("older"));
    const r = await first;
    expect(useApp.getState().session?.config.path).toBe("newer");
    expect(r.config.path).toBe("newer"); // callers see what is on screen
  });

  it("applies responses that arrive in order", async () => {
    const a = deferred<SessionView>();
    const b = deferred<SessionView>();
    const pa = requestSession(() => a.promise);
    const pb = requestSession(() => b.promise);
    a.resolve(session("a"));
    await pa;
    expect(useApp.getState().session?.config.path).toBe("a");
    b.resolve(session("b"));
    await pb;
    expect(useApp.getState().session?.config.path).toBe("b");
  });

  it("a failed request leaves the session alone", async () => {
    await requestSession(async () => session("kept"));
    await expect(requestSession(() => Promise.reject(new Error("422")))).rejects.toThrow("422");
    expect(useApp.getState().session?.config.path).toBe("kept");
  });
});

describe("progress while busy", () => {
  it("polls the back end until the job is done, then clears", async () => {
    vi.useFakeTimers();
    try {
      const job = deferred<SessionView>();
      let polls = 0;
      const api = {
        progress: async () => {
          polls++;
          return { active: true, phase: "poses", label: "Choosing torch poses", done: 50, total: 200, fraction: 0.25, elapsed_s: 3 };
        },
        importModelBytes: () => job.promise,
      } as unknown as Api;
      useApp.setState({ api });
      const file = { name: "vase.step", size: 10, arrayBuffer: async () => new ArrayBuffer(10) } as unknown as File;
      const done = loadModelFile(file, "replace");
      expect(useApp.getState().busy).toBe("Slicing vase.step…");
      await vi.advanceTimersByTimeAsync(900);
      expect(polls).toBeGreaterThanOrEqual(2);
      expect(useApp.getState().progress?.fraction).toBe(0.25);
      job.resolve({ ...session("x"), plate: null, program: null } as unknown as SessionView);
      await done;
      expect(useApp.getState().busy).toBeNull();
      expect(useApp.getState().progress).toBeNull();
      const after = polls;
      await vi.advanceTimersByTimeAsync(2000);
      expect(polls).toBe(after); // stopped
    } finally {
      vi.useRealTimers();
    }
  });
});

describe("orientation hint after a part is loaded", () => {
  const view = () =>
    ({
      ...session("x"),
      program: null,
      plate: { parts: [{ id: "p1", name: "vase.step" }], stats: null },
    }) as unknown as SessionView;
  const candidates = (bestCurrent: boolean) => [
    { up: "+Y", rotate_deg: 45, rank: 1, unsupported_mm2: 3578, layers: 249, height_mm: 498, current: bestCurrent },
    { up: "+Z", rotate_deg: 0, rank: 2, unsupported_mm2: 61000, layers: 138, height_mm: 276, current: !bestCurrent },
  ];

  async function load(bestCurrent: boolean) {
    const puts: unknown[] = [];
    const api = {
      progress: async () => ({ active: false }),
      importModelBytes: async () => view(),
      suggestOrientation: async () => ({ part_id: "p1", candidates: candidates(bestCurrent), volume_checked: true, max_overhang_deg: 30 }),
      putPart: async (id: string, u: unknown) => (puts.push([id, u]), view()),
    } as unknown as Api;
    useApp.setState({ api, toasts: [] });
    const file = { name: "vase.step", size: 10, arrayBuffer: async () => new ArrayBuffer(10) } as unknown as File;
    await loadModelFile(file, "replace");
    await new Promise((r) => setTimeout(r, 0));
    return { puts, hint: useApp.getState().toasts.find((t) => t.action) };
  }

  it("offers the better orientation, with the numbers, and applies it", async () => {
    const { puts, hint } = await load(false);
    expect(hint?.title).toBe("Stand vase.step +Y up, turned 45°?");
    expect(hint?.detail).toContain("3,578 mm² overhanging instead of 61,000 mm²");
    hint?.action?.run();
    await new Promise((r) => setTimeout(r, 0));
    expect(puts).toEqual([["p1", { up: "+Y", rotate_deg: 45 }]]);
  });

  it("says nothing when the part is already the best way up", async () => {
    const { hint } = await load(true);
    expect(hint).toBeUndefined();
  });
});

describe("robot planning after the orientation hint", () => {
  const program = (sha: string, analysis: "pending" | "done", ok = analysis === "done") =>
    ({ name: "vase.gcode", sha256: sha, analysis, ok, diagnostics: [] }) as unknown;
  const view = (tag: string, sha: string, analysis: "pending" | "done", ok?: boolean) =>
    ({
      ...session(tag),
      program: program(sha, analysis, ok),
      plate: { parts: [{ id: "p1", name: "vase.step" }], stats: null },
    }) as unknown as SessionView;
  const lying = [
    { up: "+Y", rotate_deg: 45, rank: 1, unsupported_mm2: 3578, layers: 249, height_mm: 498, current: false },
    { up: "+Z", rotate_deg: 0, rank: 2, unsupported_mm2: 61000, layers: 138, height_mm: 276, current: true },
  ];
  const file = { name: "vase.step", size: 10, arrayBuffer: async () => new ArrayBuffer(10) } as unknown as File;
  const tick = () => new Promise((r) => setTimeout(r, 0));

  it("asks about the orientation first, then plans the robot", async () => {
    const order: string[] = [];
    const busy: (string | null)[] = [];
    const unsub = useApp.subscribe((s) => busy[busy.length - 1] !== s.busy && busy.push(s.busy));
    const api = {
      progress: async () => ({ active: false }),
      importModelBytes: async () => (order.push("import"), view("sliced", "a", "pending")),
      suggestOrientation: async () => (order.push("suggest"), { part_id: "p1", candidates: lying, volume_checked: true, max_overhang_deg: 30 }),
      analyse: async () => (order.push("analyse"), view("planned", "a", "done")),
    } as unknown as Api;
    useApp.setState({ api, toasts: [], session: null });
    await loadModelFile(file, "replace");
    unsub();
    expect(order).toEqual(["import", "suggest", "analyse"]);
    expect(busy).toEqual([null, "Slicing vase.step…", null, "Scoring orientations…", null, "Planning the robot…", null]);
    expect(useApp.getState().session?.program?.analysis).toBe("done");
    expect(useApp.getState().toasts.some((t) => t.action?.label === "Apply")).toBe(true);
  });

  it("Apply during the planning: busy until the re-slice is done, and its view wins", async () => {
    const planning = deferred<SessionView>();
    const reslice = deferred<SessionView>();
    const api = {
      progress: async () => ({ active: false }),
      importModelBytes: async () => view("sliced", "a", "pending"),
      suggestOrientation: async () => ({ part_id: "p1", candidates: lying, volume_checked: true, max_overhang_deg: 30 }),
      analyse: () => planning.promise,
      putPart: () => reslice.promise,
    } as unknown as Api;
    useApp.setState({ api, toasts: [], session: null });
    const loading = loadModelFile(file, "replace");
    for (let i = 0; i < 5 && useApp.getState().busy !== "Planning the robot…"; i++) await tick();
    expect(useApp.getState().busy).toBe("Planning the robot…");
    useApp.getState().toasts.find((t) => t.action)?.action?.run();
    await tick();
    expect(useApp.getState().busy).toBe("Slicing…");
    // the back end stops the old planning and answers with the new program's pending view
    planning.resolve(view("cancelled", "b", "pending"));
    await loading;
    expect(useApp.getState().busy).toBe("Slicing…"); // still re-slicing and planning the new one
    expect(useApp.getState().session?.program?.analysis).toBe("pending");
    reslice.resolve(view("standing", "b", "done"));
    await tick();
    expect(useApp.getState().busy).toBeNull();
    expect(useApp.getState().session?.config.path).toBe("standing");
  });

  it("a pending program does not open Problems; its finished analysis with errors does", async () => {
    useApp.setState({ session: null, tab: "gcode" });
    await requestSession(async () => view("sliced", "c", "pending"));
    expect(useApp.getState().tab).toBe("gcode");
    await requestSession(async () => view("planned", "c", "done", false));
    expect(useApp.getState().tab).toBe("problems");
  });
});
