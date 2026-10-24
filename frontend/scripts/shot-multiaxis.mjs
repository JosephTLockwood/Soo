// Screens of the multi-axis viewer against the running back end (python -m arc3d_krl.app --dev,
// a part already loaded): torch-axis ticks, the overhang heat map, the joint readout.
// Usage: npm run build && node scripts/shot-multiaxis.mjs [out_dir]
import { preview } from "vite";
import { chromium } from "playwright";
import { mkdirSync } from "node:fs";
import { resolve } from "node:path";

const outDir = resolve(process.argv[2] ?? "screenshots");
mkdirSync(outDir, { recursive: true });
const server = await preview({
  preview: {
    port: 4180,
    strictPort: true,
    host: "127.0.0.1",
    proxy: Object.fromEntries(["/api", "/robot-assets", "/torch-assets", "/cell-assets"].map((k) => [k, { target: "http://127.0.0.1:8765" }])),
  },
  logLevel: "warn",
});
const browser = await chromium.launch({ args: ["--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--ignore-gpu-blocklist"] });
const ctx = await browser.newContext({ viewport: { width: 1440, height: 900 }, deviceScaleFactor: 1 });
const p = await ctx.newPage();
const errors = [];
p.on("pageerror", (e) => errors.push(String(e)));
p.on("console", (m) => m.type() === "error" && errors.push(m.text()));
await p.goto("http://127.0.0.1:4180/?t=dev&theme=dark");
await p.waitForSelector("canvas", { timeout: 30000 });
await p.waitForTimeout(2500);
// path only and fitted to the part, so the ticks and colours are visible
const click = async (loc, what) => {
  try {
    await loc.first().click({ timeout: 3000 });
  } catch {
    console.log(`(no ${what} control)`);
  }
};
await click(p.locator(".overlay").getByText("Robot", { exact: true }), "robot toggle");
await click(p.locator(".overlay").getByText("Fit", { exact: true }), "iso view");
await p.waitForTimeout(1200);
await p.screenshot({ path: `${outDir}/mx-01-axis-ticks.png` });
await click(p.locator(".overlay").getByText("Overhang", { exact: true }), "overhang toggle");
await p.waitForTimeout(800);
await p.screenshot({ path: `${outDir}/mx-02-overhang.png` });
await click(p.getByRole("tab", { name: /Joints/ }), "joints tab");
await p.waitForTimeout(800);
await p.screenshot({ path: `${outDir}/mx-03-joints.png` });
console.log(errors.length ? "page errors:\n" + errors.join("\n") : "no page errors");
await browser.close();
await server.close();
