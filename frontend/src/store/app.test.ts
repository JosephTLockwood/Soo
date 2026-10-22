// @vitest-environment jsdom
import { describe, expect, it } from "vitest";
import type { SessionView } from "@/api/types";
import { requestSession, useApp } from "./app";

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
