// Visual self-check: serves dist/ in mock mode and captures the key screens.
// Usage: npm run build && npm run screenshots [-- --out <dir>] [-- --only <name>]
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
  await p.goto(base + "?mock=1" + (theme ? `&theme=${theme}` : "") + query);
  await p.waitForSelector("header", { timeout: 15000 });
  return { p, ctx, errors };
}

const shots = {
  async "01-empty"() {
    const { p, ctx, errors } = await page("");
    await p.waitForSelector("text=Drop a G-code file");
    await p.waitForTimeout(400);
    await p.screenshot({ path: `${outDir}/01-empty.png` });
    await ctx.close();
    return errors;
  },
  async "02-part-iso"() {
    const { p, ctx, errors } = await page("&fixture=part");
    await p.waitForSelector("canvas");
    await p.waitForTimeout(1800);
    // hover a weld segment near the viewport centre to show the tooltip
    const box = await p.locator("canvas").boundingBox();
    if (box) {
      for (let dx = -60; dx <= 60; dx += 6) {
        await p.mouse.move(box.x + box.width / 2 + dx, box.y + box.height * 0.42);
        await p.waitForTimeout(60);
        if (await p.locator("text=$VEL.CP").count()) break;
      }
    }
    await p.waitForTimeout(300);
    await p.screenshot({ path: `${outDir}/02-part-iso.png` });
    await ctx.close();
    return errors;
  },
  async "03-errors-problems"() {
    const { p, ctx, errors } = await page("&fixture=errors");
    await p.waitForSelector("canvas");
    await p.waitForTimeout(1500);
    await p.locator("text=GC_RAPID_WHILE_DEPOSITING").first().click();
    await p.waitForTimeout(500);
    await p.screenshot({ path: `${outDir}/03-errors-problems.png` });
    await ctx.close();
    return errors;
  },
  async "04-config-verify"() {
    const { p, ctx, errors } = await page("&fixture=part");
    await p.waitForSelector("canvas");
    await p.getByRole("button", { name: /Tool \(TCP\)/ }).click();
    await p.getByRole("button", { name: /Speeds/ }).click();
    await p.waitForTimeout(200);
    await p.getByRole("radio", { name: "Verified" }).first().click();
    await p.waitForSelector("text=Mark [tool] as verified");
    await p.fill("#vf-by", "A. Rivera");
    await p.fill("#vf-phrase", "Confirmed by measurement on the real");
    await p.waitForTimeout(400);
    await p.screenshot({ path: `${outDir}/04-config-verify.png` });
    await ctx.close();
    return errors;
  },
  async "05-export-production-blocked"() {
    const { p, ctx, errors } = await page("&fixture=part");
    await p.waitForSelector("canvas");
    await p.waitForTimeout(800);
    await p.getByRole("button", { name: "Export", exact: true }).click();
    await p.getByRole("radio", { name: /Production/ }).click();
    await p.fill("#ex-dir", "C:\\ARC3D\\out");
    await p.getByRole("button", { name: /Try production export/ }).click();
    await p.waitForSelector("text=Refused: production export is blocked");
    await p.waitForTimeout(300);
    await p.screenshot({ path: `${outDir}/05-export-production-blocked.png` });
    await ctx.close();
    return errors;
  },
  async "06-krl-preview"() {
    const { p, ctx, errors } = await page("&fixture=part");
    await p.waitForSelector("canvas");
    await p.getByRole("tab", { name: /KRL preview/ }).click();
    await p.waitForTimeout(300);
    const list = p.getByRole("list", { name: /^KRL/ });
    const lb = await list.boundingBox();
    await p.mouse.move(lb.x + lb.width / 2, lb.y + lb.height / 2);
    await p.mouse.wheel(0, 520);
    await p.waitForTimeout(400);
    await p.locator("[role=listitem]", { hasText: "| weld b1" }).nth(3).click();
    await p.waitForTimeout(900);
    await p.screenshot({ path: `${outDir}/06-krl-preview.png` });
    await ctx.close();
    return errors;
  },
  async "07-gcode-checks"() {
    const { p, ctx, errors } = await page("&fixture=part");
    await p.waitForSelector("canvas");
    await p.getByRole("tab", { name: /Checks/ }).click();
    await p.waitForTimeout(900);
    await p.screenshot({ path: `${outDir}/07-checks.png` });
    await ctx.close();
    return errors;
  },
};

// --final: light and dark x (main = part + Problems, config = section open, export = production
// refused, errors = file with errors, krl = KRL preview) -> <out>/<light|dark>-<name>.png
if (args.includes("--final")) {
  for (const k of Object.keys(shots)) delete shots[k];
  for (const mode of ["light", "dark"]) {
    if (only && !mode.includes(only)) continue;
    const open = async (q) => {
      const ctx = await browser.newContext({ viewport: { width: vw, height: vh }, deviceScaleFactor: 1 });
      const p = await ctx.newPage();
      const errors = [];
      p.on("pageerror", (e) => errors.push(String(e)));
      await p.goto(base + `?mock=1&theme=${mode}` + q);
      await p.waitForSelector("canvas", { timeout: 15000 });
      await p.waitForTimeout(1800);
      return { p, ctx, errors };
    };
    const shot = (name, q, act) => {
      shots[`${mode}-${name}`] = async () => {
        const { p, ctx, errors } = await open(q);
        if (act) await act(p);
        await p.screenshot({ path: `${outDir}/${mode}-${name}.png` });
        await ctx.close();
        return errors;
      };
    };
    shot("main", "&fixture=part");
    shot("config", "&fixture=part", async (p) => {
      await p.getByRole("button", { name: /^Speeds/ }).click();
      await p.waitForTimeout(400);
    });
    shot("config-robot", "&fixture=part", async (p) => {
      await p.getByRole("button", { name: /^Robot model/ }).click();
      await p.waitForTimeout(300);
      await p.getByRole("button", { name: /^Robot model/ }).scrollIntoViewIfNeeded();
      await p.locator("aside [class*=overflow-y-auto]").first().evaluate((el) => el.scrollBy(0, 560));
      await p.waitForTimeout(300);
    });
    shot("config-cell", "&fixture=part", async (p) => {
      await p.getByRole("button", { name: /^Cell geometry/ }).click();
      await p.waitForTimeout(300);
      await p.locator("aside [class*=overflow-y-auto]").first().evaluate((el) => el.scrollBy(0, 2000));
      await p.waitForTimeout(300);
    });
    shot("export", "&fixture=part", async (p) => {
      await p.getByRole("button", { name: "Export", exact: true }).click();
      await p.getByRole("radio", { name: /Production/ }).click();
      await p.fill("#ex-dir", "C:\\ARC3D\\out");
      await p.getByRole("button", { name: /Try production export/ }).click();
      await p.waitForSelector("text=Refused: production export is blocked");
      await p.waitForTimeout(300);
    });
    shot("robot", "&fixture=robot", async (p) => {
      await p.getByRole("button", { name: "Next robot issue" }).click();
      await p.waitForTimeout(800);
    });
    shot("growing", "&fixture=part", async (p) => {
      const track = await p.locator('span[aria-label="Robot playback position"]').first().boundingBox();
      await p.mouse.click(track.x + track.width * 0.55, track.y + track.height / 2);
      await p.getByRole("radio", { name: "Hidden" }).click();
      await p.getByRole("button", { name: "Fit", exact: true }).click();
      await p.waitForTimeout(1200);
    });
    shot("path-only", "&fixture=part", async (p) => {
      await p.getByRole("button", { name: "Robot", exact: true }).click();
      await p.getByRole("button", { name: "Iso", exact: true }).click();
      await p.waitForTimeout(1200);
    });
    shot("ortho", "&fixture=part", async (p) => {
      await p.getByRole("button", { name: "Ortho", exact: true }).click();
      await p.waitForTimeout(1500);
    });
    shot("errors", "&fixture=errors", async (p) => {
      await p.locator("text=GC_RAPID_WHILE_DEPOSITING").first().click();
      await p.waitForTimeout(500);
    });
    shot("krl", "&fixture=part", async (p) => {
      await p.getByRole("tab", { name: /KRL preview/ }).click();
      await p.waitForTimeout(300);
      const lb = await p.getByRole("list", { name: /^KRL/ }).boundingBox();
      await p.mouse.move(lb.x + lb.width / 2, lb.y + lb.height / 2);
      await p.mouse.wheel(0, 520);
      await p.waitForTimeout(400);
      await p.locator("[role=listitem]", { hasText: "| weld b1" }).nth(3).click();
      await p.waitForTimeout(900);
    });
  }
}

// --real: same screens against the running back end (127.0.0.1:8765, token "dev").
// Changes the back end's session (program, [base]); reopens config/mock_cell.toml at the end.
if (args.includes("--real")) {
  for (const k of Object.keys(shots)) delete shots[k];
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
    if (only && !mode.includes(only)) continue;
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
    }, (p) => setBaseX(p, 1500));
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
}

let failed = false;
for (const [name, fn] of Object.entries(shots)) {
  if (only && !args.includes("--final") && !args.includes("--real") && !name.includes(only)) continue;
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
