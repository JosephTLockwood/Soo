import { describe, expect, it, vi } from "vitest";
import { ApiError, createApi, createHttpTransport, isMockMode, parseErrorBody, readToken, TOKEN_HEADER } from "./client";

describe("readToken", () => {
  it("reads ?t= from the URL", () => {
    expect(readToken("?t=abc123")).toBe("abc123");
    expect(readToken("?mock=0&t=xyz")).toBe("xyz");
  });
  it("falls back to dev when missing or blank", () => {
    expect(readToken("")).toBe("dev");
    expect(readToken("?t=")).toBe("dev");
    expect(readToken("?t=%20%20")).toBe("dev");
  });
  it("decodes URL-encoded tokens", () => {
    expect(readToken("?t=a%2Bb%3D")).toBe("a+b=");
  });
});

describe("isMockMode", () => {
  it("query wins over the build flag", () => {
    expect(isMockMode("?mock=1", undefined)).toBe(true);
    expect(isMockMode("?mock", undefined)).toBe(true);
    expect(isMockMode("?mock=0", "1")).toBe(false);
  });
  it("uses VITE_MOCK otherwise", () => {
    expect(isMockMode("", "1")).toBe(true);
    expect(isMockMode("", undefined)).toBe(false);
    expect(isMockMode("?t=x", "0")).toBe(false);
  });
});

function fakeFetch(status: number, body: unknown) {
  return vi.fn(async (_url: RequestInfo | URL, _init?: RequestInit) =>
    new Response(typeof body === "string" ? body : JSON.stringify(body), { status, headers: { "Content-Type": "application/json" } }),
  );
}

describe("http transport", () => {
  it("sends the token on every request except health", async () => {
    const f = fakeFetch(200, { ok: 1 });
    const api = createApi(createHttpTransport("tok", f as unknown as typeof fetch));
    await api.health();
    await api.session();
    await api.programText("a.gcode", "G21");
    const h0 = f.mock.calls[0][1]!.headers as Record<string, string>;
    const h1 = f.mock.calls[1][1]!.headers as Record<string, string>;
    const h2 = f.mock.calls[2][1]!.headers as Record<string, string>;
    expect(h0[TOKEN_HEADER]).toBeUndefined();
    expect(h1[TOKEN_HEADER]).toBe("tok");
    expect(h2[TOKEN_HEADER]).toBe("tok");
    expect(h2["Content-Type"]).toBe("application/json");
    expect(f.mock.calls[2][0]).toBe("/api/program/text");
    expect(JSON.parse(f.mock.calls[2][1]!.body as string)).toEqual({ name: "a.gcode", text: "G21" });
  });

  it("encodes section names in the path", async () => {
    const f = fakeFetch(200, {});
    const api = createApi(createHttpTransport("t", f as unknown as typeof fetch));
    await api.putSection("work_frame", { status: "mock", values: {}, note: "", verified_by: null, verified_on: null });
    expect(f.mock.calls[0][0]).toBe("/api/config/sections/work_frame");
    expect(f.mock.calls[0][1]!.method).toBe("PUT");
  });

  it("turns 409 into an ApiError with reasons", async () => {
    const f = fakeFetch(409, { status: "blocked", detail: "production export blocked", reasons: ["a", "b"] });
    const api = createApi(createHttpTransport("t", f as unknown as typeof fetch));
    const e = await api.exportKrl({ mode: "production", out_dir: "C:/x" }).catch((x) => x);
    expect(e).toBeInstanceOf(ApiError);
    expect(e.status).toBe(409);
    expect(e.reasons).toEqual(["a", "b"]);
    expect(e.detail).toBe("production export blocked");
  });

  it("uploads packs as raw bytes and removes them with DELETE; rejected packs keep their reasons", async () => {
    const f = fakeFetch(200, { status: "installed" });
    const api = createApi(createHttpTransport("tok", f as unknown as typeof fetch));
    const bytes = new Uint8Array([80, 75, 3, 4]).buffer;
    await api.importPackBytes("my robot.soopack", bytes, true);
    const [url, init] = f.mock.calls[0];
    expect(url).toBe("/api/packs/import?name=my%20robot.soopack&replace=true");
    expect((init!.headers as Record<string, string>)["Content-Type"]).toBe("application/octet-stream");
    expect(init!.body).toBe(bytes);
    await api.removePack("torch", "a b");
    expect(f.mock.calls[1][0]).toBe("/api/packs/torch/a%20b");
    expect(f.mock.calls[1][1]!.method).toBe("DELETE");
    const bad = createApi(createHttpTransport("tok", fakeFetch(422, { detail: "pack rejected: 2 problem(s)", status: "invalid", reasons: ["a", "b"] }) as unknown as typeof fetch));
    const e = await bad.importPackPath("C:/x.soopack").catch((x) => x);
    expect(e).toBeInstanceOf(ApiError);
    expect(e.reasons).toEqual(["a", "b"]);
  });

  it("network failure becomes status 0", async () => {
    const f = vi.fn(async () => {
      throw new TypeError("Failed to fetch");
    });
    const api = createApi(createHttpTransport("t", f as unknown as typeof fetch));
    const e = await api.session().catch((x) => x);
    expect(e).toBeInstanceOf(ApiError);
    expect(e.status).toBe(0);
  });
});

describe("parseErrorBody", () => {
  const diag = { severity: "error", code: "CFG_SPEEDS", message: "[speeds] min > max", line: null, text: null };
  it("reads 422 diagnostics at top level", () => {
    const e = parseErrorBody(422, { detail: "config does not validate", status: "errors", diagnostics: [diag] });
    expect(e.diagnostics).toHaveLength(1);
    expect(e.detail).toBe("config does not validate");
  });
  it("reads payloads nested in FastAPI's detail dict", () => {
    const e = parseErrorBody(409, { detail: { status: "blocked", reasons: ["x"] } });
    expect(e.reasons).toEqual(["x"]);
    expect(e.detail).toBe("Production export blocked");
    const e2 = parseErrorBody(422, { detail: { status: "errors", diagnostics: [diag] } });
    expect(e2.diagnostics[0].code).toBe("CFG_SPEEDS");
    expect(e2.detail).toBe("[speeds] min > max");
  });
  it("flattens FastAPI request-validation errors", () => {
    const e = parseErrorBody(422, { detail: [{ loc: ["body", "path"], msg: "field required" }] });
    expect(e.detail).toBe("body.path: field required");
  });
  it("marks 501 as not-desktop", () => {
    const e = parseErrorBody(501, { detail: "file dialogs are only available in the desktop app" });
    expect(e.isNotDesktop).toBe(true);
    expect(e.detail).toMatch(/desktop/);
  });
  it("handles non-JSON bodies", () => {
    expect(parseErrorBody(500, "Internal Server Error").detail).toBe("Internal Server Error");
    expect(parseErrorBody(401, "").detail).toMatch(/token/);
  });
});
