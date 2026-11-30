# ARC3D — questions for the team / sponsor

Each answer unblocks a specific piece of the converter. Items marked **[blocks production]**
must be answered (and the value verified on the cell) before production export can be enabled.
Record answers in `config/cell.toml` with `status = "verified"`, plus who verified it and when.

## 0. What the KUKA quotation tells us (added 2026-10-21)

From KUKA's quotation for 4D Systems (confidential; technical configuration only, not committed).
Two identical robot systems are on the order. Confirm that what was delivered matches.

- **Robot:** KR 6 R1840-2 arc HW, art. 355822 (KR CYBERTECH nano-2 ARC), positionally accurate robot option
- **Controller:** KR C5 dualcab, **KSS 8.7 UL**, EtherNet/IP adapter + CIP Safety, smartPAD-2
- **Options:** **KUKA.ArcTech Basic 3.8**, KUKA.PathMode 1.0, KUKA.LoadDataDetermination 7.2,
  KUKA.SafeOperation 3.6 UL, KUKA.GripperSpotTech 5.0, KUKA.EtherNet/IP M/S 5.1
- **Welding:** Fronius TPS 400i MV water-cooled push system, robot interface **RI MOD/i CC EtherCAT**,
  MTB 500i W R/45°/L209/H107 torch, CrashBox /i PAP XL, MHP 700i hosepack, WF 25i R feeder,
  contact tip and feed roller for **1.2 mm (0.045") wire**, Robacta Reamer V Easy (without wire cutter)
- **Integration:** "Arc Ready Robot": KUKA mounted the weld equipment, set up the robot ↔ Fronius
  communication and ran basic weld trials at their facility

What this answers or changes:
- The weld on/off interface will almost certainly be **ArcTech** (ArcOn / ArcSwi / ArcOff inline forms with weld data
  sets) over the EtherCAT link KUKA already configured. Soo's production weld output should target ArcTech Basic 3.8.
- Tool load can be measured with KUKA.LoadDataDetermination (installed).
- **Ask KUKA or the team for the WorkVisual project / controller archive from the Arc Ready integration.** It contains
  the configured I/O, ArcTech settings and weld data sets, and probably a tool already defined.

## 1. NX / CAM side
- [ ] NX version and CAM module in use (Mill/Additive/Multi-axis Deposition? "Robotics"/Robot Machining add-on licensed?)
- [ ] Which postprocessor writes our G-code? Is it a stock post, Post Builder, or Post Configurator? Can we edit it?
- [ ] **Get one real sample file** from that post, ideally a small single-layer part and a two-layer part. The parser is locked only after this arrives.
- [ ] How should deposition on/off be marked? Options: custom M-code (currently testing `M100`/`M101`), an NX "operation start/end" event, or a user-defined event (UDE) in the post. **[blocks production]**
- [ ] Units (G20/G21), absolute vs incremental, plane-select (G17/18/19) and arc (G2/G3, I/J/K vs R) conventions the post emits
- [ ] Does the output carry tool orientation (A/B/C words, or I/J/K tool-axis vectors)? If so, which convention? (NX A/B/C ≠ KUKA A/B/C.)
- [ ] Feed units: mm/min? Is F in the file the weld travel speed we actually intend to run?
- [ ] Where is the G-code origin (part zero) relative to the table? Who decides that, and is it fixed per fixture?
- [ ] Layer change / dwell / interpass cooling: is it emitted in the G-code (G4? custom code?) or handled by the operator?
- [ ] Typical program size (lines / moves per part)? This decides how we split KRL files.

## 2. KUKA controller (KR C5)
- [ ] **KSS version** (smartPAD: Help → Info). **[blocks production]**
- [ ] Installed option/tech packages: **KUKA.ArcTech** (Basic/Advanced? version)? KUKA.CNC? KUKA.Sim license? WorkVisual version?
- [ ] Fieldbus to the Fronius: EtherNet/IP, PROFINET, or EtherCAT? Which bus coupler/option is in the TPS 400i? **[blocks production]**
- [ ] Calibrated **TOOL** (TCP XYZ + ABC) for the MTB 500i 45° torch at the intended stick-out, measured on the robot (XYZ 4-point + ABC 2-point or World). Tool number to use. **[blocks production]**
- [ ] **Tool load data** (mass, CoG, inertia) for torch + CrashBox + hosepack. Was KUKA.LoadDataDetermination run? **[blocks production]**
- [ ] Calibrated **BASE** for the weld table (3-point), and the base number to use. **[blocks production]**
- [ ] Home position (axis values) and a safe approach/retract height policy
- [ ] Software limit switches / workspace monitoring / SafeOperation configuration. We will not touch it, but we need the limits for validation.
- [ ] Preferred program structure: one `.src` per part or per layer? Max file size the team is comfortable loading? Folder on the controller (`R1\Program\...`)?
- [ ] Will programs be run in T1 first with reduced speed? Who signs off the first powered run?
- [ ] Preferred motion approximation (`C_DIS`/`C_VEL`) and `$APO.CDIS` value for welded paths, or exact stop everywhere for v1?
- [ ] **Orientation speed** `$VEL.ORI1` / `$VEL.ORI2` as `BAS(#INITMOV)` sets them on our controller (or what the
  program should set). Soo times moves by `$VEL.CP` only, so a torch turning on the spot takes longer than its
  cycle-time estimate, and its joint-speed warnings skip such moves. (Added 2026-10-23.)
- [ ] S/T (Status/Turn) policy: does the team want explicit S/T on the first PTP, taken from a taught point? **[blocks production]**

## 3. KUKA ↔ Fronius interface
- [ ] Interface type: ArcTech-managed (KRL `ARC_ON`/`ARC_SWI`/`ARC_OFF` inline forms) or plain I/O driven from our KRL? **[blocks production]**
- [ ] Signal map: arc-on, robot-ready, gas test, wire inch, error reset, arc-established/current-flow, main-current signal, job number bits, etc. (Fronius TPS/i interface signal list). Which `$OUT`/`$IN` indices or ArcTech channel? **[blocks production]**
- [ ] Mode: Job mode vs characteristic (synergic) mode vs parameter selection internal? **[blocks production]**
- [ ] Fronius **job numbers** and what each job is (wire, gas, WFS, trim, arc length correction). **[blocks production]**
- [ ] Ignition/crater timings: pre-gas, start current, crater fill, post-gas. Set in the job or in KRL?
- [ ] How should the robot wait for arc established, and what happens on ignition failure (timeout, retry, abort)?
- [ ] Reamer (Robacta Reamer V Easy): cleaning position, signals, how often (every N layers?) **[blocks production for auto-cleaning]**

## 4. Process
- [ ] Wire material and diameter, shielding gas
- [ ] Qualified weld parameters per bead: WFS, travel speed range, CTWD/stick-out, torch work/travel angle
- [ ] Max weld travel speed and max non-weld travel speed we want enforced (converter limits)
- [ ] Interpass temperature / dwell policy
- [ ] Substrate plate size and clamping. Is the print volume limited by fixtures?

## 5. Cell & validation
- [ ] Controller OS: the KUKA quotation lists **KSS 8.7 UL** (not iiQKA.OS2). The team believed iiQKA.OS2. **Confirm on the smartPAD (Help → Info)**. The KRL dialect and the right simulator depend on it. **[blocks production]**
- [ ] **iiQWorks.Sim** (available to us): which edition, Basic or Advanced? Is the **Virtual Robot Controller (VRC)** add-on licensed? Can it load our exported `.src/.dat`, and for which controller OS?
- [x] ~~Robot kinematics, motion ranges and speeds~~: confirmed by the KUKA datasheet 0000-355-822 V3.1 (see `docs/cell_cad_findings.md` §9). Still needed: the controller's **software** limits ($SOFTN_END / $SOFTP_END).
- [ ] Bead width and layer height for our weld settings, at least nominal. Since 2026-10-23 this one value
  (config Bead size, `[process]`) is both the bead the slicer plans parts with (layer height = bead height,
  step-over a % of the width) and the bead the as-built collision check models.

Step-by-step for turning the mock config into the real one: `docs/MAKING_CONFIG_REAL.md`.
- [ ] Robot kinematic data for the **KR 6 R1840-2 arc HW**: axis dimensions (datasheet dimension drawing), joint limits as configured on our controller ($SOFTN_END / $SOFTP_END), and max joint speeds. **Unlocks the in-app reach / singularity / joint-limit check.**
- [ ] Per-axis robot CAD (one model per link A1–A6, from KUKA's download portal) so the app can animate the robot and check collisions. The cell STEP has the robot as one rigid block.
- [ ] Torch + CrashBox CAD at the real mounting, for torch collision checks.
- [ ] Is **KUKA.Sim** (or RoboDK, or WorkVisual-only) available for checking generated programs? Which version?
- [ ] Is `Cell_ASM.step` the as-built layout? Findings in `docs/cell_cad_findings.md`. Note the file is in **inches** (converted to mm by the script).
- [ ] Timestamp parts identified from the CAD: `2026-09-14-…` = robot controller, smartPAD-2, `ax0025` (unknown, outside guarding); `260911_181116` = torch stack on the A6 flange; `260911_181514` = COORDSYS_S + 2 unknown parts on the upper arm. Confirm, and say what `ax0025`, `AID016_S`, `AE0021_S` are.
- [ ] Is the CAD robot origin KUKA's $ROBROOT (base underside, on A1)? It looks like it but can't be proven from the CAD. Is $ROBROOT offset from $WORLD on the controller?
- [ ] CAD oddities to fix or explain: torch stack overlaps the flange by ~22 mm, robot is 1.5 mm off pedestal centre, table legs sink 3.2 mm into the pallet.
- [ ] Measured robot base → table position (tape/laser), to sanity-check the CAD nominal
- [ ] Who is the safety owner for the cell, and what is the sign-off procedure before a program runs with the arc enabled?

## 5b. Support-free printing with a tilted torch (added 2026-10-23)

Soo can now tilt the torch into overhangs (`[deposition]`, docs/ARCHITECTURE.md "Torch tilt in
the slicer"). Its limits are example values until these are answered:

- [ ] **Is a 2-axis tilt/rotate positioner possible for the cell?** It changes the best design: keep
  the melt pool flat by moving the part, not the torch. Overhangs beyond the limits (the 60 deg ramp,
  the roof of a hollow cube, the Benchy's bow and cabin roof) need it or support. **[changes the design]**
- [ ] From the weld procedure: the **allowed torch tilt** from vertical, and **lead/lag** (push/drag)
  angle. **[blocks production of tilted programs]**
- [ ] The **steepest overhang per weld position** (flat, horizontal, vertical-up, overhead) that the
  procedure qualifies, with the wire, gas and parameters used. **[blocks production of tilted programs]**
- [ ] Does the controller have what smoothed LIN with changing orientation needs (KSS 8.7 approximation
  `C_DIS`/`C_VEL` with `$ORI_TYPE`; any option package)? Soo writes exact-stop LINs today.
- [ ] Contact-tip-to-work distance and the real nozzle diameter: the robot check models the nozzle as a
  13 mm capsule 17 mm above the wire tip, and a tilted nozzle's rim comes close to fresh metal.
- [ ] **Changing the arm configuration between beads** (added 2026-10-25, updated 2026-11-30): since
  2026-11-10 Soo does this where a part needs it, with a regrip between beads: a lift (0-400 mm), a PTP to
  the new posture and a lower, at `[speeds] regrip_axis_percent` of the axis speeds (section 7). Is a PTP
  between beads acceptable in the KRL, and with what retract height and axis speed?
- [ ] **Allowed deviation of the torch axis** (added 2026-10-25): the published planners (docs/RESEARCH_POSE_PLANNING.md)
  avoid collisions by tilting the tool axis a little, only where needed, within a cone. For GMAW that angle changes the
  bead, so it must come from the weld procedure: how many degrees may the torch axis deviate from the slicer's axis?
- [ ] **Travel height for PTP moves** (added 2026-10-25): unwinding A6 with a PTP at travel removed the lying vase's
  winding errors in an experiment, but with the 5 mm travel lift the torch swept into the table and fresh metal. If PTP
  travel is wanted, at what height above the part may the torch travel?
- [ ] **Tilt near the table** (added 2026-10-25): the upright vase needed no limit (the planner finds turns
  that keep the forearm clear), but the vase lying on its side leans 45° at table level over long stretches
  and the forearm met the table again and again (23 collisions on 2026-10-25; with the regrips of 2026-11-10
  it plans with 0 errors, in about 10 minutes and with 29 weld-turn warnings). Should Soo cap the tilt within some height
  of the table (and flag the overhang instead), or is "stand the part up" (Suggest orientation) enough?
- [ ] Orientation speed (`$VEL.ORI1/2`, section 2) also decides whether a leaning torch on a small loop
  (it turns a full turn about the vertical in a loop a few mm round) slows the weld travel down.

## 6. Tooling / licences (architecture decision)
- [ ] Does the university / 4D Systems already hold licences for RoboDK, KUKA|prc (Association for Robots in Architecture membership), NX Robotics, or KUKA.Sim?
- [ ] Budget for any paid tool, and is a standalone Windows app (current preference) still the target?

## 7. Spline blocks and regrips (added 2026-11-10): confirm in the simulator before use

Soo can now write each bead as one spline block (`[krl] bead_motion = "spline"`, off by default) and
changes the arm's posture between beads with a joint move (regrip). Both use KRL that was written
from memory of the KSS 8.x manuals, not checked against them or run:

- [ ] `SPLINE WITH $VEL.CP=<m/s>` ... `SLIN {frame}` ... `ENDSPLINE` compiles on KSS 8.7, and a segment may
  carry `WITH $VEL.CP=` for a speed change inside the block.
- [ ] `TRIGGER WHEN PATH=0 ONSTART DELAY=0 DO <flag>=TRUE` before the first segment fires at the block's
  start point; `TRIGGER WHEN PATH=0 DELAY=0 DO <flag>=FALSE` before the last segment fires at its end.
- [ ] What the robot does at a corner between two SLIN segments (slows down, how far), and how close two
  points of a block may be. Soo keeps exact-stop LINs for a bead with two points at one place.
- [ ] `$ORI_TYPE=#VAR` set before the block applies to its segments (the robot check assumes the tool
  turns the shortest way along each segment, as for a LIN).
- [ ] With ArcTech: beads are an ARC spline block with ARC SWITCH / ARC OFF segments; get the exact form
  from the ArcTech Basic 3.8 manual or a program taught on the controller.
- [ ] `BAS(#VEL_PTP,n)` then `PTP {A1 ..,A6 ..}`: the axis values come from Soo's `[robot]` model. Jog each
  axis and compare signs and zero positions (ARCHITECTURE items 12-13) before any regrip runs.
- [ ] Slicer, infill: on a part with a constant section every infill bead starts at one of four points
  (rows alternate 0/90 deg). Do the starts need spreading (rotate the raster a few degrees per layer,
  or shift the rows), and is a dwell between layers wanted (interpass temperature)?
- [ ] Slicer, walls between one and two beads thick: Soo welds one centre bead up to 8.1 mm (6 mm bead,
  4.2 mm step-over) and two beads above. If the process can change the bead width (travel speed or
  weave), say over what range and Soo can fit the bead to the wall instead.
- [ ] Split programs: every part module starts with a `HALT` (one Start press per part). For production,
  would you rather have a flag set by the main module that a part tests, or no stop at all?
- [ ] The same statement is the program's first motion (the posture at the first point, right after
  `PTP $AXIS_ACT`). Would you rather the program started with `PTP HOME` and a planned approach? That
  needs the HOME axis values and a retract height (section 2).
