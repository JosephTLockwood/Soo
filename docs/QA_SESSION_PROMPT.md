# Prompt for a fresh "make it bulletproof" session

Paste everything below the line into a new Claude Code session opened in `C:\Users\joeoj\arc3d-krl`.

---

You're taking over QA and hardening of **Soo**, an offline Windows desktop app that converts
Siemens NX G-code into KUKA KRL for LSSU's ARC3D wire-arc additive (WAAM) welding cell, and
simulates the robot. The app works and is feature-complete for now; your job is to make it
**bulletproof: a user should not be able to find a bug, crash, freeze, confusing state or
wrong number**. Find problems, fix them, and prove each fix with a test.

## Read first (in this order)
1. `BRIEF.md`: the project and its **hard constraints** (never invent machine values; mock vs
   production; weld state only from configured markers; fail loudly with line + reason;
   traceability; NOT CHECKED is said out loud). These override everything, including "make it
   pass".
2. `README.md`, `docs/USER_GUIDE.md`, `docs/ARCHITECTURE.md` (incl. the KUKA double-check list
   and the flange-convention section), `docs/API.md`, `docs/PACKS.md`, `docs/ROADMAP.md`,
   `docs/QUESTIONS.md`.
3. Skim `src/arc3d_krl/` (gcode → toolpath → plan → robot check → krl → export, analysis,
   packs, robots library, app/ FastAPI back end + pywebview shell) and `frontend/src/`
   (React + three.js).

## How to run things
- Python: `.venv\Scripts\python -m pytest -q -p no:cacheprovider` (≈ 420+ tests).
- Front end: `cd frontend; npm test; npm run build` (≈ 90 vitest tests).
- App for testing: `.venv\Scripts\python -m arc3d_krl.app --dev --port 8765` (API + built UI,
  token `dev`), then drive `http://127.0.0.1:8765/?t=dev` with Playwright (installed in
  `frontend/node_modules`). `node scripts/e2e_smoke.mjs` is the existing end-to-end test
  (`SOO_URL` to change the port).
- Packaged app: `scripts\build_app.ps1` or PyInstaller with `packaging/arc3d.spec`; test a
  built exe headless with `dist\Soo.exe --dev --port <p>`.
- CI: GitHub Actions on every push (`gh run list -R JosephTLockwood/Soo`); private repo
  `JosephTLockwood/Soo`. Commit identity is the user's own; end commit messages with
  `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.

## Rules that bit the previous session (follow them)
- **Never** take full-screen screenshots or send OS-level keystrokes: the user is working on
  this machine. Screenshot only the app page (headless browser) and close any process you start.
- Many files have **CRLF** line endings; shell heredocs mangle `\n` and backslashes. Prefer the
  Edit tool, or Python scripts that read bytes, normalise, edit, and write back the original
  line endings. `config/*.toml` and `examples/*.gcode` must stay **LF** (their hashes are in
  the KRL header and golden file; `.gitattributes` pins this).
- Gate commits on the real test exit codes (not on `| tail`), and run **both** suites (Python
  and front end) before every push.
- `tests/golden/A3D_SQUARE.src` is the reviewed KRL. Regenerate with `UPDATE_GOLDEN=1` only
  for intended changes, and read the diff.
- Tests built for older geometry use helpers in `tests/conftest.py` (`legacy_tool`,
  `corner_origin`, `with_nominal_tcp`). Keep them meaningful; don't loosen assertions to go green.
- The Settings file `%APPDATA%\arc3d-krl\settings.json` remembers the last config; the dev
  server shares it, so reopen `config/mock_cell.toml` after tests that open other configs.
- Don't change real-cell semantics without a reason and a note: KUKA `$FLANGE` convention for
  `[tool]` (Z out of the flange), work origin at the table centre, CAD-nominal TCP
  `{X 107, Y 0, Z 306.6, A 0, B -45, C 0}`, torch neck down at HOME, orientation A = 0.

## What to do
1. **Inventory**: list every user-facing feature and every input (G-code, every config field,
   pickers, packs, export, dialogs, theme, layer/playback controls, drag-and-drop, keyboard
   shortcuts) and every back-end endpoint.
2. **Attack each one** and write a test for every bug you find:
   - G-code: fuzz (random/garbage/huge/empty files, binary, BOM, CRLF/CR, 1M-line files, weird
     numbers like `1e3`, `.5`, `-0`, unicode), arcs at extreme radii/tolerances, marker edge
     cases. Nothing may crash, hang, be silently dropped, or produce KRL that differs from the
     program's meaning.
   - Config: every field at boundaries (0, negative, huge, NaN, text, empty), status
     transitions (unknown/mock/verified, verify dialog), save/save-as/reopen round trips,
     unknown sections, configs referencing removed packs.
   - **Performance**: every user action must respond within ~2 s on the examples and stay
     usable on a 100k-move program; any pathological case must stop early with a clear message
     (there was a 5-minute freeze from a tilted torch; make sure no other one exists — e.g.
     orientation C, odd tool frames, tiny bead sizes, huge cell boxes, many layers).
   - Concurrency: rapid edits, edits during analysis, switching files mid-analysis, double clicks.
   - Robot check: verify FK/IK against the KUKA URDF library, joint-limit edges, singularity
     bands, collisions (cell boxes, as-built), the robot drawn matching the numbers.
   - KRL: every output validates line by line (the krl guard), module splitting, names ≤ 24
     chars, CRLF, traceability for every LIN/TRIGGER, mock labels always present, production
     always blocked. Write a KRL syntax sanity checker if useful.
   - Packs: malicious zips (zip-slip, bombs, symlinks), wrong kinds, version mismatches,
     replace/remove, persistence across restarts.
   - UI: every screen in both themes at 1280×800 and 1920×1080; empty/loading/error states;
     keyboard focus; nothing overlaps or clips; no console errors; the robot is visible at
     start-up and after every change.
   - Packaged exe: starts, serves the UI, examples load, closes cleanly, no dev-only code.
3. **Fix** what you find (small, focused commits; tests first or alongside). If something is a
   design question (e.g. needs a decision from the team or touches a hard constraint), list it
   instead of guessing.
4. Finish with a short QA report in `docs/QA_REPORT.md`: what was tested, what was found and
   fixed (with test names), what remains (ranked), and how to re-run everything.

Work in small verified steps, explain choices briefly as you go, and flag anything KUKA- or
welding-specific a non-expert should double-check.
