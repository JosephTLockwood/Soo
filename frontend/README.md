# Soo front end (ARC3D)

React + three.js UI for the ARC3D G-code → KRL converter. The app name, project name and
icon live in `src/brand.ts` (icon: `src/assets/icon.svg`, favicon: `public/icon.svg`, both
copied from `branding/icon.svg`); `index.html` repeats the name in `<title>`. It talks only to the local
FastAPI back end (`src/arc3d_krl/app/`) over `/api`, as specified in `docs/API.md`.
Fully offline: fonts are bundled (@fontsource), no CDNs, no other network calls.

Stack (exact versions in `package.json`): Vite 6, React 18, TypeScript (strict),
three.js + @react-three/fiber 8 + drei 9, Tailwind 3, Radix primitives, zustand,
lucide-react, @tanstack/react-virtual, vitest, Playwright (screenshots only).
Fonts (bundled): IBM Plex Sans and IBM Plex Mono.

## Run

```powershell
cd frontend
npm install

# Dev against the real back end (start it first from the repo root):
#   .venv\Scripts\python -m arc3d_krl.app --dev        # serves 127.0.0.1:8765, token "dev"
npm run dev                  # http://127.0.0.1:5173  (proxies /api → 8765)

# Dev without a back end, using built-in fixture data:
npm run dev:mock             # or open http://127.0.0.1:5173/?mock=1

npm run build                # tsc --noEmit + vite build → frontend/dist (served by the back end at "/")
npm run typecheck
npm test                     # vitest
npm run screenshots          # after a build: serves dist in mock mode, writes screenshots/*.png
```

`npm run screenshots -- --real --out screenshots/final` shoots light + dark against the
running back end on 8765 (token `dev`): it opens the examples, moves `[base]` out of reach for
the robot-failure shot, and reopens `config/mock_cell.toml` afterwards.
`npm run screenshots` takes `--out <dir>`, `--only <name>`, `--theme <name>` and
`--size 1280x800`; `--final --out screenshots/final` renders light and dark versions of the
main screen, config panel, export dialog, ortho view, error file and KRL preview. It needs `npx playwright install chromium` once.

## Appearance (light / dark)

One layout, two looks, both on the LSSU palette (Laker Blue #00568F, Laker Gold #FFC526):

- **Dark: Graphite.** Navy-tinted graphite surfaces, crisp 1px lines.
- **Light: Blueprint.** Off-white paper, Laker Blue ink, fine blue grid, square corners.

The top bar has a System / Light / Dark switch. System follows Windows
(`prefers-color-scheme`) and is the default; the choice is kept in localStorage
(`arc3d.themeMode`). The resolved look is `<html data-theme="graphite | blueprint">`.

Switching changes colours only, never positions: both looks share IBM Plex Sans/Mono, the
type scale, the top-bar/sidebar sizes, the title block in the corner of the 3D view and the
camera (perspective by default; Persp / Ortho in the view toolbar, shortcut O). All visual
values are tokens in `src/index.css`; `src/theme.ts` maps modes to looks. Gold is the UI
accent only (primary button, active tab, dark focus ring); welds are red-orange; "mock"
status and warnings use a separate caution orange and always carry an icon and a label.

## Robot simulation (API v1.1)

`ProgramView.robot` (optional, so an older back end still works) drives:

- **3D:** the arm as simple capsules between the sample points (base → A2 → A3 → wrist →
  flange → TCP), discs on A2/A3, the torch from flange to TCP, translucent `cell` boxes. The
  arm turns red on a sample that is not ok; issues get a red/orange tick on the path.
  Toolbar **Robot** (shortcut R) switches between Path only and Path + robot.
- **Playback bar:** play/pause (Space), 1×/5×/25× real path time ($VEL.CP), scrubber with
  issue marks, previous/next issue. The current sample's G-code line becomes the selection,
  so the source viewer and KRL preview follow. Clicking a path segment jumps playback there.
- **Growing part:** with the robot shown, beads deposited up to the current sample are
  solid; beads still to come are faint or hidden ("Ahead" toggle in the playback bar). A
  collision issue's bead (the `bead` field, or "bead N" in the message) is drawn in red
  while playback is on that move. Clicking a robot issue in Problems moves playback there.
- **Joint panel** above the title block: A1–A6 with each joint's limits as a small bar; A5
  is highlighted near the wrist singularity (`[robot]` wrist_singularity_deg /
  wrist_warning_deg, back-end defaults 1° / 5° when absent).
- **Collisions:** the cell box named in a collision message ("forearm vs Weld table …") turns
  red; an as-built collision's bead (`bead` field, else parsed from "… from bead 1 (layer 0 …)") is drawn red. Grouped issues (`last_move` / `last_line`)
  show their line range ("L10–L14") and scrub to their first move. Problems
  collapses repeated issues with the same code on the same line ("+N more on this line").
- **Status:** title block "Robot check" row and the Problems stage track ("Robot · nominal
  model" / "not checked" with the reason). Wording is always MOCK / NOT VERIFIED, never safe.

`src/mock/robot.ts` is a simple geometric 6-axis solver (CAD dims d1 425, a1 170, a2 810,
a3 210, d4 837, d6 80 mm; home flange at 1087, 0, 1445) with a crude torch-vs-deposited-bead
check, used only in mock mode.

Config editors: `[robot]` (dims, joint limit pairs, optional speed/home lists, wrist
thresholds), `[cell]` (named boxes) and `[process]` (bead width/height, clearance) have their
own editors; any section the UI does not
know gets a plain key/value editor (`src/components/config/editors.tsx`).

## URL parameters

| param | effect |
|---|---|
| `t=<token>` | session token sent as `X-Arc3d-Token` (the desktop shell sets it; default `dev`) |
| `mock=1` | use the in-browser mock back end (same as building with `VITE_MOCK=1`); `mock=0` forces the real one |
| `fixture=part \| errors \| robot \| big` | mock only: preload the multi-layer arc part (robot checked, no issues), the file with errors (robot not checked), the robot reach demo (robot-stage errors), or a ~100k-move program |
| `desktop=1` | mock only: pretend to be the desktop shell (native dialogs return paths instead of 501) |
| `theme=light \| dark \| system` | start in that appearance (overrides the stored choice) |

## Mock mode

`src/mock/` is a stand-in for the back end, for UI work and screenshots. `fixtures.ts`
holds a hand-written `ConfigView` (unknown, mock and verified sections) and G-code
generators; `sim.ts` is a small G-code interpreter (G0–G3, markers, strict errors,
layers, plan checks, KRL in the converter's format with a trace); `backend.ts` answers
every endpoint with the contract's status codes (422 validation, 409 production
blocked, 501 dialogs). Dropping any G-code file works in mock mode too. The mock is
never used for real exports and is code-split out of the main chunk.

## Structure

```
src/
  api/          types.ts (docs/API.md types), client.ts (token, transport, error parsing)
  brand.ts      app name / icon;  theme.ts  design directions
  store/app.ts  zustand store + actions (open/save/put/export/select), derived-data cache
  lib/          geometry (merged buffers, layer filter, screen-space picking, camera fit),
                trace lookup, KRL name rules, KRL tokenizer, formatting
  components/
    TopBar, EmptyState, StatsStrip, ExportDialog, Overlays (toasts, path prompt, drop)
    viewport/   Viewport (overlays, legend, layer bar, hover card), Scene (three.js),
                Robot (arm, cell boxes, playback driver), RobotOverlay (playback bar, joints)
    panels/     Problems, G-code, KRL preview, Checks & report; virtualised CodeView
    config/     sidebar, section cards, editors (schema / boxes / key-value), verify dialog
    ui/         button, dialog, tooltip, inputs, segmented, select, badges (shadcn style)
  mock/         fixtures, simulator, mock back end
scripts/screenshots.mjs
screenshots/   reference screenshots (1440×900); final/ = light + dark; options/ = the earlier design options (history)
```

## Behaviour notes

- **3D**: Z up (camera `up = +Z`). One merged buffer per category: welds as fat lines
  (`LineSegments2`, shaded by height/layer), non-weld G1 travel as thin slate-blue fat
  lines, rapids dashed grey. Picking is screen-space over the visible segments
  (≈2 ms for 100k segments), so there are no per-move objects. Render loop is on demand.
- **Layers**: non-deposit moves have `layer: null`, so for filtering they belong to the
  layer of the next deposit move (trailing moves to the last one).
- **Selection**: one selected G-code line, shared by the 3D view, G-code viewer, KRL
  preview (via `krl.trace`, falling back to the `; L<n>` comment) and Problems.
- **Config** with `path: null` is the back end's built-in example ("Mock example (built-in)");
  Save then behaves as Save as. Notes and "verified by" are kept to one line without control
  characters (the back end rejects them).
- **Config edits** are PUT 650 ms after the last keystroke; a 422 keeps the edits on
  screen with the diagnostics. Verified values are read-only; setting a section to
  Verified needs a name, a date and the typed sentence "Confirmed by measurement on the
  real cell". Moving away from Verified clears `verified_by`/`verified_on`.
- **Browser mode** (no desktop shell): dialogs return 501, so G-code opens through a file
  input, config open/save ask for a path, the export folder is a text field, and
  "Show in Explorer" is hidden.
- Nothing in the UI calls an export "ready" or "safe"; the output-class pill is always shown.
