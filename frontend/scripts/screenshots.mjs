// Visual self-check: serves dist/ against the running back end and captures the key screens.
// Usage: python -m arc3d_krl.app --dev (in another shell), npm run build, then
//        npm run screenshots [-- --out <dir>] [-- --only <name>]
import { preview } from "vite";
import { chromium } from "playwright";
import { mkdirSync } from "node:fs";
import { resolve } from "node:path";

const args = process.argv.slice(2);
const arg = (k, d) => {
  const i = args.indexOf(k);
  return i >= 0 ? args[i + 1] : d;
};
const outDir = resolve(arg("--out", "screenshots"));
const only = arg("--only", null);
const theme = arg("--theme", null);
const [vw, vh] = arg("--size", "1440x900").split("x").map(Number);
mkdirSync(outDir, { recursive: true });

// preview serves dist/ and proxies /api to the back end on 8765 (vite.config.ts), for --real
const server = await preview({
  preview: { port: 4179, strictPort: true, host: "127.0.0.1", proxy: { "/api": { target: "http://127.0.0.1:8765" }, "/robot-assets": { target: "http://127.0.0.1:8765" }, "/torch-assets": { target: "http://127.0.0.1:8765" } } },
  logLevel: "warn",
});
const base = "http://127.0.0.1:4179/";
const browser = await chromium.launch({ args: ["--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--ignore-gpu-blocklist"] });

async function page(query) {
  const ctx = await browser.newContext({ viewport: { width: vw, height: vh }, deviceScaleFactor: 1 });
  const p = await ctx.newPage();
  const errors = [];
  p.on("pageerror", (e) => errors.push(String(e)));
  p.on("console", (m) => m.type() === "error" && errors.push(m.text()));
  await p.goto(base + "?t=dev" + (theme ? `&theme=${theme}` : "") + query);
  await p.waitForSelector("header", { timeout: 15000 });
  return { p, ctx, errors };
}

// The screens are taken against the running back end (127.0.0.1:8765, token "dev").
// This changes the back end's session (program, [base]); config/mock_cell.toml is reopened at the end.
const shots = {};
const repo = "C:/Users/joeoj/arc3d-krl";
const api = async (p, method, path, body) =>
  p.evaluate(
    async ([method, path, body]) => {
      const r = await fetch(path, { method, headers: { "Content-Type": "application/json", "X-Arc3d-Token": "dev" }, body: body ? JSON.stringify(body) : undefined });
      return { status: r.status, body: await r.json() };
    },
    [method, path, body],
  );
const setBaseX = async (p, x) => {
  const s = (await api(p, "GET", "/api/session")).body;
  const sec = s.config.sections.find((x) => x.name === "base");
  const values = structuredClone(sec.values);
  values.frame.x = x;
  const note = sec.note.replace(/[\u0000-\u001f\u2028\u2029]+/g, " ");
  const r = await api(p, "PUT", "/api/config/sections/base", { status: sec.status, values, note, verified_by: null, verified_on: null });
  if (r.status !== 200) throw new Error("PUT base " + r.status + " " + JSON.stringify(r.body).slice(0, 200));
};
const restore = async (p) => {
  await api(p, "POST", "/api/config/open", { path: `${repo}/config/mock_cell.toml` });
};
for (const mode of ["light", "dark"]) {
  const open = async (file, prep) => {
    const ctx = await browser.newContext({ viewport: { width: vw, height: vh }, deviceScaleFactor: 1 });
    const p = await ctx.newPage();
    const errors = [];
    p.on("pageerror", (e) => errors.push(String(e)));
    await p.goto(base + `?t=dev&theme=${mode}`);
    await p.waitForSelector("header", { timeout: 15000 });
    await restore(p);
    if (prep) await prep(p);
    await api(p, "POST", "/api/program/open", { path: `${repo}/examples/${file}` });
    await p.reload();
    await p.waitForSelector("canvas", { timeout: 15000 });
    await p.waitForTimeout(1800);
    return { p, ctx, errors };
  };
  const shot = (name, file, act, prep) => {
    shots[`${mode}-${name}`] = async () => {
      const { p, ctx, errors } = await open(file, prep);
      try {
        if (act) await act(p);
        await p.screenshot({ path: `${outDir}/${mode}-${name}.png` });
      } finally {
        await restore(p);
        await ctx.close();
      }
      return errors;
    };
  };
  shot("main", "two_layer_arcs.gcode");
  shot("robot-fail", "two_layer_arcs.gcode", async (p) => {
    await p.getByRole("button", { name: "Next robot issue" }).click();
    await p.waitForTimeout(800);
  }, (p) => setBaseX(p, 1600));  // part of the path out of reach (1500: all reachable; 1650: all out; measured 2026-11-10)
  shot("growing", "two_layer_arcs.gcode", async (p) => {
    const track = await p.locator('span[aria-label="Robot playback position"]').first().boundingBox();
    await p.mouse.click(track.x + track.width * 0.62, track.y + track.height / 2);
    await p.getByRole("radio", { name: "Hidden" }).click();
    await p.waitForTimeout(1200);
  });
  shot("config", "two_layer_arcs.gcode", async (p) => {
    await p.getByRole("button", { name: /^Robot model/ }).click();
    await p.waitForTimeout(300);
    await p.locator("aside [class*=overflow-y-auto]").first().evaluate((el) => el.scrollBy(0, 560));
    await p.waitForTimeout(300);
  });
  shot("export", "two_layer_arcs.gcode", async (p) => {
    await p.getByRole("button", { name: "Export", exact: true }).click();
    await p.getByRole("radio", { name: /Production/ }).click();
    await p.fill("#ex-dir", "C:\\ARC3D\\out");
    await p.getByRole("button", { name: /Try production export/ }).click();
    await p.waitForSelector("text=Refused: production export is blocked");
    await p.waitForTimeout(300);
  });
  shot("errors", "errors.gcode", async (p) => {
    await p.locator("text=GC_RAPID_WHILE_DEPOSITING").first().click();
    await p.waitForTimeout(500);
  });
  shot("checks", "two_layer_arcs.gcode", async (p) => {
    await p.getByRole("tab", { name: /Checks/ }).click();
    await p.waitForTimeout(600);
  });
}

let failed = false;
for (const [name, fn] of Object.entries(shots)) {
  if (only && !name.includes(only)) continue;
  try {
    const errs = await fn();
    console.log(`${name}: ok${errs.length ? `  (console errors: ${errs.slice(0, 3).join(" | ")})` : ""}`);
  } catch (e) {
    failed = true;
    console.log(`${name}: FAILED ${e.message.split("\n")[0]}`);
  }
}
await browser.close();
await new Promise((r) => server.httpServer.close(r));
process.exit(failed ? 1 : 0);
