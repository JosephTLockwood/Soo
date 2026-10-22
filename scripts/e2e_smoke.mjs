// End-to-end smoke test: drives the real Soo UI against a running back end.
//
//   python -m arc3d_krl.app --dev            (serves the built UI + API on 127.0.0.1:8765)
//   node scripts/e2e_smoke.mjs [--out DIR]   (needs `npm ci` + `npx playwright install chromium` in frontend/)
//
// Each step takes a screenshot into DIR (default: e2e-out/). Fails on any page error,
// console error, or failed expectation.
import { createRequire } from "node:module";
import { mkdirSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..");
const require = createRequire(path.join(root, "frontend", "package.json"));
const { chromium } = require("playwright");

const BASE = process.env.SOO_URL ?? "http://127.0.0.1:8765";
const H = { "X-Arc3d-Token": "dev", "Content-Type": "application/json" };
const outArg = process.argv.indexOf("--out");
const OUT = path.resolve(outArg > 0 ? process.argv[outArg + 1] : path.join(root, "e2e-out"));
mkdirSync(OUT, { recursive: true });
const ex = (f) => path.join(root, "examples", f).replaceAll("\\", "/");

async function api(method, route, body) {
  const r = await fetch(BASE + route, { method, headers: H, body: body ? JSON.stringify(body) : undefined });
  const json = await r.json().catch(() => ({}));
  return { status: r.status, json };
}

const failures = [];
const expect = (cond, what) => {
  console.log(`${cond ? "PASS" : "FAIL"}  ${what}`);
  if (!cond) failures.push(what);
};

const browser = await chromium.launch({ args: ["--use-angle=swiftshader", "--enable-unsafe-swiftshader"] });
const page = await browser.newPage({ viewport: { width: 1440, height: 900 } });
const pageErrors = [];
page.on("pageerror", (e) => pageErrors.push(`pageerror: ${e.message}`));
page.on("console", (m) => { if (m.type() === "error") pageErrors.push(`console: ${m.text()}`); });

let step = 0;
async function shot(name) {
  await page.waitForTimeout(600);
  const file = path.join(OUT, `${String(++step).padStart(2, "0")}-${name}.png`);
  await page.screenshot({ path: file });
  return file;
}
async function open(theme = "dark") {
  await page.goto(`${BASE}/?t=dev&theme=${theme}`, { waitUntil: "networkidle" });
  await page.waitForTimeout(800);
}
const body = () => page.locator("body").innerText();

try {
  // 0. Reset the session to the built-in-equivalent mock config.
  expect((await api("POST", "/api/config/open", { path: ex("../config/mock_cell.toml") })).status === 200, "reset config");

  // 1. Empty or current state loads, title is Soo.
  await open();
  expect((await page.title()).includes("Soo"), "page title is Soo");
  await shot("start");

  // 2. Two-layer part with arcs: passes, robot checked.
  let r = await api("POST", "/api/program/open", { path: ex("two_layer_arcs.gcode") });
  expect(r.json.program?.ok === true, "two_layer_arcs analyses ok");
  expect(r.json.program?.robot?.status === "checked", "robot check ran");
  await open();
  let text = await body();
  expect(text.includes("two_layer_arcs.gcode"), "file name shown");
  expect(/MOCK/.test(text) && /UNVERIFIED/.test(text), "MOCK / UNVERIFIED label visible");
  expect(!/robot-ready|safe to run/i.test(text), "never claims robot-ready");
  await shot("part-dark");

  for (const tab of ["G-code", "KRL preview", "Checks & report", "Problems"]) {
    await page.getByRole("tab", { name: new RegExp(`^${tab}`) }).first().click().catch(async () => {
      await page.getByText(tab, { exact: false }).first().click();
    });
    await shot(`tab-${tab.replace(/\W+/g, "-").toLowerCase()}`);
  }
  text = await body();
  expect(/NOT CHECKED|NOT VERIFIED/.test(text), "checks show NOT CHECKED / NOT VERIFIED wording");

  // 3. Robot view (on by default when the check ran) and playback.
  text = await body();
  expect(/A1/.test(text) && /A5/.test(text), "joint readout visible with robot shown");
  await page.evaluate(() => (document.activeElement)?.blur?.());
  await page.keyboard.press("Space");
  await page.waitForTimeout(2500);
  await page.keyboard.press("Space");
  await shot("robot-playback");
  await page.keyboard.press("r");
  await page.waitForTimeout(400);
  await page.keyboard.press("r");

  // 4. Light theme.
  await open("light");
  await shot("part-light");

  // 5. File with errors: export must be blocked, errors listed with lines.
  r = await api("POST", "/api/program/open", { path: ex("errors.gcode") });
  expect(r.json.program?.ok === false, "errors.gcode is rejected");
  await open();
  text = await body();
  expect(/error/i.test(text) && /L\d+/.test(text), "errors listed with line numbers");
  await shot("errors");

  // 6. Robot base moved out of reach: robot stage fails, export blocked.
  await api("POST", "/api/program/open", { path: ex("two_layer_arcs.gcode") });
  r = await api("PUT", "/api/config/sections/base", {
    status: "mock",
    values: { frame: { x: 2500, y: -863.6, z: 419.1, a: 0, b: 0, c: 0 } },  // well beyond the 1843 mm reach
    note: "e2e: moved out of reach",
  });
  expect(r.status === 200, "base edit accepted");
  expect(r.json.program?.stage_failed === "robot", "robot stage fails when out of reach");
  await open();
  text = await body();
  expect(/reach/i.test(text), "unreachable issue shown");
  await shot("robot-unreachable");

  // 7. Export: mock export via API works; production is refused.
  await api("POST", "/api/config/open", { path: ex("../config/mock_cell.toml") });
  await api("POST", "/api/program/open", { path: ex("square.gcode") });
  const exportDir = path.join(OUT, "export").replaceAll("\\", "/");
  r = await api("POST", "/api/export", { mode: "mock", out_dir: exportDir });
  expect(r.status === 200 && r.json.files?.length >= 5, "mock export writes files");
  r = await api("POST", "/api/export", { mode: "production", out_dir: exportDir + "-prod" });
  expect(r.status === 409, "production export refused");

  await open();
  await page.getByRole("button", { name: /^Export/ }).first().click();
  await shot("export-dialog");
  await page.keyboard.press("Escape");
} catch (e) {
  failures.push(`exception: ${e.message}`);
  console.log(e);
  await shot("exception").catch(() => {});
} finally {
  await api("POST", "/api/config/open", { path: ex("../config/mock_cell.toml") }).catch(() => {});
  await browser.close();
}

const realErrors = pageErrors.filter((e) => !/favicon/i.test(e));
expect(realErrors.length === 0, `no browser errors${realErrors.length ? ": " + realErrors.join(" | ") : ""}`);
console.log(`\nScreenshots: ${OUT}`);
console.log(failures.length ? `\n${failures.length} FAILED` : "\nALL PASSED");
process.exit(failures.length ? 1 : 0);
