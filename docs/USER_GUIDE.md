# Soo user guide

Soo turns the toolpath NX writes for a part (G-code) into a program the KUKA robot in the
ARC3D cell can run (KRL). It shows you the path in 3D, checks it, and writes the KRL files
plus a report. It never talks to the robot: you move the files to a simulator or the
controller yourself.

> **Everything Soo writes today is "MOCK / OFFLINE-GENERATED, UNVERIFIED KRL".** It is for
> looking at, simulating and reviewing, not for running with the arc on. Production export
> stays blocked until the cell's real values are measured and the missing pieces exist (the
> app lists them under *Checks & report*).

## How the cell prints a part

The robot carries a Fronius MIG torch. With the arc on it melts wire and lays a **bead** of
metal; beads side by side make a **layer**; layer on layer makes the part (WAAM, wire-arc
additive manufacturing). Moves with the arc off are **travel** moves. Soo's job is to keep
those two apart without any doubt: the arc only turns on at the deposition-start marker in
the G-code (`M100` for now) and off at the stop marker (`M101`), never from anything else.

## Start

Double-click `Soo.exe`. It opens a window; nothing is installed and nothing goes online.
It follows your Windows light/dark setting; the screen-sun-moon switch at the top right
overrides it.

## The screen

| Area | What it is |
|---|---|
| **Top bar** | Open… (G-code, or a STEP / STL part to slice), Export and the theme switch. The orange **MOCK · OFFLINE-GENERATED · UNVERIFIED** label is always there on purpose. While Soo works, a **progress pill** shows what it is doing (reading, slicing, planning, choosing torch poses, robot check), how far it is when that is counted, and for how long; hover it for details. You can keep looking around meanwhile. |
| **Left: Parts & slicing** | Only when the program was sliced from parts: each part's placement, and the bead and layer settings (see "Start from a part"). |
| **Left: Robot** | The robot and torch in use (**Change robot…**, **Change torch…**) and the joint angles A1–A6 at the point shown. |
| **Left: Cell config** | Every machine value Soo uses, each with a status (see below). The three icons in its header are **Open config…**, **Save** and **Save as…**. Below the sections are the conversion settings: assume mm when the file has no units, arc chord tolerance, dwell P units, and the most motions per KRL module. |
| **Centre: 3D view** | The path. **Orange** = welding, **blue** = travel, **dashed grey** = rapid. A green ring = arc on, a red dot = arc off. Drag to rotate, right-drag to pan, wheel to zoom; Iso / Top / Front / Fit / Cell, Persp / Ortho. **Robot** shows the arm on the path (see "Robot simulation"). The layer slider shows the part up to a layer, or one layer alone. |
| **Title block** | Program name, PASSED or number of errors, moves, beads, layers, weld and travel length, estimated time. |
| **Bottom tabs** | **Problems** (errors and warnings, each with its G-code line), **G-code** (the file, with problem lines marked), **KRL preview** (what will be exported), **Checks & report**, **Joints** (A1–A6 along the path). |

Click a move in 3D to jump to its G-code line, or click a line to find its move.

### Keys

| Key | Does |
|---|---|
| Ctrl+O | Open a G-code file or a part |
| Ctrl+S / Ctrl+Shift+S | Save the cell config / save it under a new name |
| Ctrl+E | Export (when a program is loaded) |
| 1 / 2 / 3 / 4 / F | Iso / Top / Front / Cell / Fit |
| O | Perspective / orthographic |
| R | Robot on / off |
| Space | Play / pause the robot along the path (robot shown) |
| Esc | Clear the selection |

The single-letter keys work when you are not typing in a field and no dialog is open.

With no program loaded, the start screen offers built-in examples: Round tube, Square tube,
Cone, Pointed cone, Two layers with arcs, and File with errors (deliberate mistakes).

## Typical session

1. **Open the G-code** (Open…, Ctrl+O, or drag the file onto the window; the Open dialog lists
   `.gcode`, `.nc`, `.ngc`, `.tap` and `.txt`). Or drop a STEP / STL
   part and let Soo slice it (next section).
2. **Read the Problems tab.** Every error names its line and why. Fix the G-code or the NX
   post and reopen; Soo never guesses or quietly skips a line it doesn't understand.
3. **Look at the path.** Is welding only where you expect? Do travel moves clear the part?
   Use the layer slider to step through.
4. **Check the cell config** on the left (next section).
5. **Export** (mock). Choose a folder; Soo writes the `.src` and `.dat` files, a report
   (`_report.md`, `_report.json`) and a copy of the exact config it used.
6. Load the KRL into the simulator (iiQWorks.Sim / KUKA.Sim / RoboDK) and review it there.

## Start from a part (STEP / STL)

Soo can make the G-code itself from a part model, so you don't need a separate CAM or slicer
program to try a part:

1. **Drag a `.step`, `.stp` or `.stl` file onto the window** (or Open…). Soo cuts it into flat
   layers one bead high and writes one bead per perimeter loop, plus zig-zag infill inside.
   Each bead gets its own weld on (M100) and off (M101). The result is ordinary G-code: the
   same checks, 3D view and KRL export as a file from NX. While the part is read and sliced, a
   laker locks up through the Soo Locks; once slicing is done the top bar's progress pill takes
   over for the robot planning, which can take minutes on a big part.
   **Orientation hint:** right after slicing, before any robot planning, Soo runs Suggest
   orientation (below). If another up axis or turn ranks first (less overhang, or it fits the work
   volume), a note offers it with the numbers and an **Apply** button. CAD files are often saved
   Y-up, so a part may arrive lying down. The robot planning starts once the hint is shown; Apply
   (or any other change) stops it at once and plans the part the new way.
2. **Drop another part while one is loaded:** the window splits in two. Drop on the left,
   **Add to plate**, to slice it together with what's there (placed beside it, every layer
   visits every part). Drop on the right, **Replace**, to start over with only the new file.
   G-code can't be added to a plate, only opened in place of it. With Open…, Soo asks.
3. **Parts & slicing** (left) sets, per part, which model axis points **up**, a **turn**
   about the vertical, and where its footprint **centre** sits in the G-code frame (0, 0 is
   the work origin, the table centre in the mock config). Below that are the bead width, the
   layer height (= the bead height), **step-over** (centre-to-centre distance of neighbouring
   beads, as a % of the bead width, so it follows the width; the mm is shown under it),
   perimeters, infill, weld speed and the overhang limit. A change applies when you press Enter
   or leave the field, and the part is sliced again.
   **One bead size:** bead width and layer height *are* the config's **Bead size** section
   (`[process]`), the bead the robot check's as-built model uses too. Changing them here changes
   that section (keeping its status; the config then has unsaved changes), and changing the
   section re-slices the parts. A verified Bead size can only be changed in the config (set it
   back to Mock first). Only while Bead size is Unknown does the slicer keep its own bead; the
   panel then says the as-built check is not run. The line under the fields says which bead is
   in force.
   **Suggest orientation** (in an open part) tries every up axis and the turns 0, 45, 90 and
   135° and scores them by the area the slicer would flag as overhanging, summed over all
   layers, then the worst layer, then height. It lists the best turn of each up axis (and the
   current one), with whether the footprint fits the `[limits]` work volume; **Apply** sets it.
   With flat layers a turn never changes an overhang: it only decides the fit. Nothing changes
   until you apply a row.
   **Tilt the torch into overhangs** (on by default) uses the config's **Torch angles and overhang**
   section (`[deposition]`): where the model leans out beyond the layer below by more than the flat
   position's limit, a wall bead's torch leans out across the bead's path, towards the open side, up to
   the allowed tilt, smoothly along the bead, plus the lead/lag angle. Infill stays vertical (it is
   welded onto the layer below). Leaning loops alternate direction layer by layer, so the robot's
   wrist does not wind up. A roof or
   bridge over open space is closed with rings from its edge inward, each welded onto the side of the
   one before. Every bead steeper than the limit for its weld position is listed under Problems
   (*beyond the [deposition] limit … needs support, another build direction or a positioner*), and so is
   every bead with nothing to weld onto. Tilting the torch does not remove gravity. With the section
   unknown the torch stays vertical and Problems says so. The test parts in `examples/parts/` of the
   source checkout (ramps at 30, 45 and 60 deg, a hollow cube) show each case; they are not shipped
   beside `Soo.exe`.
4. **Read the Problems tab.** The slicer's findings are listed first, tagged SLICE, each
   pointing at the first layer it affects:
   - *overhangs the layer below*: model area with nothing underneath to weld onto;
   - *not covered by any bead*: features smaller or thinner than the bead, or gaps;
   - *thinner than the bead … one bead on its centre line*: thin walls are still welded,
     but the bead is wider than the model there;
   - *too small for any bead pattern … one short bead each* (info): a pin or strut narrower than
     the bead all round gets one short bead through its centre, as long as deposits its volume;
   - *the mesh is not closed*: an STL with holes; sections there may be incomplete. Where a
     layer's outline is left open by such a hole, Soo closes it straight across and says so
     (SLICE_OPEN_SECTION, a warning);
   - SLICE_ONE_BEAD_WALL (info): a wall between one and two beads thick is written as one bead;
   - SLICE_EMPTY_LAYER (a warning): a layer with no bead at all although more of the part lies
     above it.

The bead settings are **example values, not a qualified weld procedure**. A sliced program's
export also writes the G-code (`<name>_source.gcode`) next to the KRL, and the report lists the
parts and settings it was made from.

STEP files carry their unit and are read in mm. STL has no unit and is read as mm. Soo slices
closed solids; a STEP of surfaces only is refused. An STL of several solids that touch or overlap
is sliced as their union.

**Example: the vase.** The team's `vase.step` (not in the repo) is saved Y-up, so it arrives lying
on its side and the hint offers to stand it up (+Y up, turned 45°) once it is read and sliced, in
under a minute. Apply it: standing, it is about 80,000 moves, about 20 s to slice again, then 2-3
minutes of robot planning, shown by the progress pill. Its foot flares out right
at the table, so the torch leans the full 45° there; the planner finds turns of the torch that keep
the forearm clear of the table, and the robot check passes with no errors (mock cell). Lying on its
side it also passes with no robot errors, but it has far more leaning loops: the planning takes
about 10 minutes and Problems lists about 30 weld-turn warnings (ROBOT_WELD_TURN). Standing it up
is the better choice, as the hint said. (Times and counts: the corpus baseline of 2026-11-10 on the
development computer, `tools/corpus/baseline/`; expect other times on yours.)

## Cell config and the three statuses

| Status | Meaning |
|---|---|
| **UNKNOWN** (red) | No value yet. Soo won't make one up. |
| **MOCK** (orange) | An example value, good enough for previews and simulation. Every mock value is labelled MOCK inside the KRL. |
| **VERIFIED** (green) | Measured or confirmed on the real cell, with who and when. |

Sections include the deposition markers, the torch TCP (measured on the robot, not taken
from the catalogue), tool load, the table BASE frame, where the G-code origin sits on the
table, torch orientation, the home position, speeds, the allowed work volume, the weld
interface, the robot model, the cell geometry, the bead size, and the torch angles and
overhang limits.

**Home position** holds the HOME axis angles A1 to A6 (set its status to Mock or Verified, or
the values are not used) and two switches, both off by default:

- **Start from home** (`[krl] home_at_start`): the program goes to HOME, then with a joint move
  to above the first point, then straight down onto it. The way from wherever the arm is to HOME
  is not checked.
- **Return home at the end** (`[krl] home_at_end`): after the last point the torch lifts straight
  up (the work frame's Z), then the arm goes to HOME with a joint move.

Soo picks the lift itself: the lowest of 25, 50, 100, 200 and 400 mm (inside the work volume)
at which the whole way passes the robot check: joint limits, the cell, and the part as built.
The 3D playback shows both motions. Where no lift passes, or HOME or
`[speeds] regrip_axis_percent` (the speed of joint moves) is missing, the move is left out of
the KRL and a **ROBOT_HOME** warning says why. Fixtures and clamps are not modelled: look at
the way home in the simulator before running it.

**Marking something verified** opens a confirmation: who verified it, the date, and a
confirmation that it was measured on the real cell. A verified value is locked; to change it,
set it back to Mock first (or verify the new value again).

The built-in config ("Mock example") has CAD-based example values. For the real cell, open
`config/cell.template.toml` from the source checkout (everything unknown), fill it in as values
are measured, and save it under a new name. With only `Soo.exe`, use **Save as…** on the built-in
config instead and edit the copy. Soo reopens the last config you used.

One setting has no field in the app yet and is set by editing the `.toml` in a text editor
(then **Open config…** again): `[speeds] regrip_axis_percent` (1-100), the speed of the joint
moves Soo adds, as a % of the axis speeds. The built-in config has 10; the template does not have
the key. Without it the KRL does not set the arm's posture at the first point, and a program that
needs a regrip (see "Robot simulation") is an error.

**Conversion settings** (the sliders button in the top bar) hold how the G-code is read and the
KRL is written. They are saved with the config:

- **Assume mm**, **Arc chord tolerance**, **Dwell P units**: how the G-code is read.
- **Write each bead as a spline block** (`[krl] bead_motion = "spline"`): one spline block of
  straight SLIN segments per bead instead of exact-stop LINs. Off by default: the spline syntax
  is not yet confirmed on the controller.
- **Max motions per KRL module**: larger programs are split into part modules.
- **Stop at the start of each part module** (`[krl] part_halt`): on by default, a split program
  HALTs before every part, one Start press each. Off: the parts run on, and a part selected on
  its own starts moving from wherever the arm is.

**Weld parameters** are in the config section "Bead size and weld parameters" (`[process]`), all
optional: wire diameter and feed speed, current, voltage, job number, shielding gas and its flow.
Soo writes them into the KRL header and warns (`PLAN_BEAD_OVERFILL`) when the wire fed at a
move's weld speed is more metal than a bead of the given width x height can hold. It does not
send them to the power source: the weld interface is still the mock flag.

## Reading the report

`Checks & report` and `_report.md` list what was checked and what was **not**:

- **passed**: checked against the config values (which may themselves be mock).
- **NOT CHECKED**: no such check exists yet, or its data is unknown.
- **NOT RUN**: skipped because an earlier step failed.
- **Why production export is blocked**: the to-do list for the real cell.

Nothing Soo outputs is "robot-ready". A program goes to the robot only after the team's own
sign-off: simulator, then a slow dry run in T1 with the arc disabled, then a single bead on
scrap.

## Robot simulation

Soo can show the KR 6 R1840-2 following the path and check, every few millimetres, that
each point is reachable, no joint passes its limit, the wrist stays away from its
singularity (straight wrist, A5 near 0), the arm doesn't flip configuration mid-move, and
the arm and torch don't hit the table, pedestal, reamer or the part printed so far. Its
dimensions are measured from the cell CAD and **not yet verified** against KUKA's data, so
treat a "passed" as a good sign, not proof. KUKA's own simulator remains the reference.

**Robot** above the 3D view (or the R key) shows and hides the arm. With it shown, the bar under
the view plays the program: play / pause (Space), speed 1× / 5× / 25×, jump to the previous or
next robot issue, a slider along the path, and **Ahead: Faint / Hidden** for the part of the path
not yet welded. The Robot group on the left shows A1–A6 at that point.

When the program gives the torch a tool axis but not its turn about the wire (Soo's slicer does
this for tilted beads), Soo **chooses the turn** for every move so the wrist stays away from its
singularity, the joints stay inside their limits and nothing collides; the Problems tab lists what
it traded off, and every move for which no turn works is an error at its line.

Soo also chooses the arm's posture per run of moves. Where the arm has to change posture between
two beads it adds a **regrip** after the travel move: a lift, a joint move (PTP) and a lower. The
KRL's first motion is a joint move to the posture the check found for the first point. Both need
`[speeds] regrip_axis_percent` (see "Cell config"). These joint targets come from the robot
model, so check them in the simulator before any of it runs.

Reading the robot messages:

- **ROBOT_POSE_INFEASIBLE** (an error): no turn about the wire gives a posture that passes, at
  the line or run of lines it names (L… or L…-L…). Change the tool axis (the slicer's tilt), the
  part's place or the cell.
- **ROBOT_REGRIP_SPEED** (an error): the program needs a regrip and `[speeds]
  regrip_axis_percent` is not set.
- **ROBOT_REGRIP_INFEASIBLE** (an error): the arm has to change posture after the line named
  and no lift lets it.
- **ROBOT_WELD_TURN** (a warning): the torch has to turn more than 35° about the wire inside a bead
  because no smaller turn works there. The arm can do it; check what it does to the bead.
- **Joint speed** warnings are estimates from `$VEL.CP` (the path speed). They ignore acceleration
  and the controller's orientation speed limits (`$VEL.ORI1/2`, which Soo doesn't know). Moves that
  mostly turn the torch in place get no estimate. An info line lists them instead: expect them to
  take longer than the cycle-time estimate.
- The as-built line in Checks names the bead it modelled (for example "bead 6 x 2 mm"): the config's
  Bead size, the same bead the slicer used.

- **Torch axis** (legend, top right) draws a short tick along the torch on every welded move that
  has a tool axis.
- **Overhang** (legend, for a sliced part) colours the welds by overhang: teal is supported, amber
  is close to the limit for its weld position, red is beyond it or has nothing below.
- **Joints** (bottom tab) charts A1–A6 along the whole checked path, with the joint limits dashed
  and the wrist singularity band on A5; click a chart to move the robot to that point.

## Your own robot, torch or cell (packs)

A **pack** (`.soopack` file) adds a robot, a torch or a cell layout without changing Soo. Someone
makes it from the STEP files with `tools/make_pack.py` (step by step in `docs/PACKS.md`), and you
import it:

- **Robot:** Robot group → **Change robot…** → **Import robot pack…**. It appears under **Custom**.
- **Torch:** **Choose torch…** (Tool (TCP) section, or the torch line in the Robot group) →
  **Import torch pack…**. Choosing a torch sets the torch model and its collision capsules; the TCP
  frame only changes if you switch that on, because a TCP from CAD is not a measured TCP.
- **Cell:** Cell geometry section → **Import cell…**. Soo lists the boxes that would be added,
  removed or changed, with the numbers. **Apply to [cell]** writes them; **Cancel** changes nothing.

Soo checks every pack before it keeps it and lists every problem it finds. Anything taken from a
pack is **Mock**, with a note naming the pack. Imported packs live in
`%APPDATA%\arc3d-krl\library`; remove one by hovering it in the picker and clicking the bin.
A config that uses an imported pack needs that pack imported to open, so pass the `.soopack`
along with the `.toml`.

## Using Soo from an AI assistant

Soo can also be driven by an AI assistant (Claude Desktop, Claude Code) through an MCP server:
the assistant slices, converts and reads the report by running Soo itself. Setup and the list of
tools are in [MCP.md](MCP.md). What it produces is the same MOCK / unverified KRL as the app's, and
it cannot mark anything in the config verified or unblock production export: those stay with you.

## When something looks wrong

| You see | Usually means |
|---|---|
| "units unknown" | The file has no `G21` (mm) or `G20` (inch) before the first move. |
| "deposition marker shares its line" | Put `M100`/`M101` on their own lines. |
| "G0 rapid while deposition is ON" | A bead wasn't closed with `M101` before a rapid. |
| "E values … never imply welding" | The file comes from a 3D-printer slicer, not the NX post. |
| An unknown M-code | Ask the NX post owner what it is for; Soo won't guess. |
| Export button disabled | There are errors (see the Problems tab), the robot planning is still running (wait for the progress pill), or no folder is chosen yet. |
| "Production export blocked" | Expected for now; the reasons are the remaining to-do list. |

## Words

**G-code**: the toolpath language NX writes. **KRL**: KUKA's robot language. **TCP**: the
tool centre point, the wire tip the robot steers. **BASE**: the table's coordinate frame.
**Bead / layer**: one weld run / one level of beads. **Rapid / travel**: moves with the arc
off. **Singularity**: a pose where the robot would need to spin joints extremely fast.
**T1**: the robot's reduced-speed manual mode. **Mock**: example value, not measured.
