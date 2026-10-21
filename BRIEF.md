# ARC3D: NX G-code → KUKA KRL converter

## What we're building

ARC3D is a senior project at Lake Superior State University, sponsored by 4D Systems. It is a robotic metal 3D-printing cell that uses Wire Arc Additive Manufacturing (WAAM): a KUKA arm moves a Fronius MIG torch and lays down weld beads layer by layer.

Toolpaths are made in **Siemens NX** and come out as G-code/NC. The KUKA controller only runs **KRL**. We need a Windows tool that:

1. reads the NX G-code,
2. works out where metal is deposited and where the torch is only travelling,
3. puts the path into the robot's work frame with a sensible torch orientation, and
4. writes KRL with weld on/off events in the right places,

so the program can be checked in simulation and on the controller before it ever runs for real.

```
Part CAD → NX CAM → G-code → [this tool] → KRL (.src/.dat) → KUKA sim / controller check → robot
```

This is an **offline** generator. It never connects to the robot.

## Hardware (confirmed)

| Item | Detail |
|---|---|
| Robot | KUKA **KR 6 R1840-2 arc HW** (art. 355822): 6 axes, 6 kg payload, 1843 mm reach, hollow wrist. This is not the plain KR 6 R1840-2. |
| Controller | KR C5 with smartPAD-2. The KSS version and option packages are **unknown**. |
| Power source | Fronius TPS 400i, water-cooled MIG/MAG |
| Torch | Fronius MTB 500i W R/45°/L209/H107 (45° neck), MHP 700i hosepack, CrashBox /i PAP XL |
| Cleaning | Fronius Robacta Reamer V Easy |
| Cell | About 8×8 ft guarded cell, custom pedestal, weld table |

## Cell CAD: `C:\Users\joeoj\Downloads\Cell_ASM.step`

This is a 220 MB STEP (AP214) export from Autodesk, in millimetres. It holds the **cell layout**, not a part to print: guarding mesh panels and door hardware, `Weldtable.asm` (top and legs), `Pedstal_ASM`, `RA_REAMER_V_EASY`, a pallet, a `COORDSYS_S` part, and a few parts named only by timestamp (`2026-09-14-…`, `260911_…`) that are probably the robot and torch models. Confirm what they are.

Possible uses:
- Read off the nominal robot-base → table-top transform. That gives a starting BASE frame, which still has to be calibrated on the real cell.
- Get the table bounds and print-volume limits for validation.
- Supply collision geometry for a later reach and collision check.

## Hard constraints (these are what actually matter)

This tool makes programs for a welding robot. A wrong guess here can burn, crash or injure, so these rules hold:

- **Never invent machine values.** That covers I/O addresses, fieldbus type, TCP, BASE, Fronius job numbers and S/T configuration bits. If a value is unknown, it comes from config and is clearly marked as unknown or mock.
- **Two output modes.** *Mock/preview* may use example values, but it must be labelled as such inside the generated KRL. *Production* export is blocked while any required value is missing or unverified. Nothing is ever called "robot-ready" just because it exported. The first output class is always *offline-generated, unverified KRL*.
- **Weld state is explicit.** Deposition starts and stops come only from configured markers. For now these are the test markers `M100` (start) and `M101` (stop); the real convention, such as a custom M-code, an operation marker or a modified NX post, has not been decided yet. Never infer welding from a bare `G1`, from `E` values or from spindle codes. The arc is never on during travel.
- **Fail loudly.** Any command that is unknown, ambiguous or unsupported and could affect motion or process state is an error. Each error points to its source line and gives a reason. Nothing is silently dropped or replaced.
- **Keep traceability.** Every KRL motion should trace back to the G-code line it came from.
- **The torch geometry is not KRL A/B/C.** The 45° neck lives in the TOOL frame, which needs a measured TCP. Don't derive the TCP from "209 mm". NX A/B/C words don't map directly to KUKA A/B/C either.
- **Reachability and collisions are unproven** until they are checked against the real kinematics. If no such check has run, the output says so.
- Physical safety systems are never bypassed or worked around.

Two technical gotchas to get right:
- `$VEL.CP` is in **m/s**, while G-code F is usually mm/min. Weld travel speed and non-weld travel speed have separate, configurable limits.
- KRL advance run (look-ahead) means an I/O statement placed next to a `LIN` does **not** fire exactly at that point. Weld on/off sync must be designed for this, for example with trigger-based switching, or kept in mock form until the interface is known.

## Unknowns (design so these can be filled in later)

- KSS version and installed tech packages (ArcTech? which fieldbus?)
- Calibrated TCP, BASE, and tool load
- How the KUKA and Fronius talk to each other: interface, signal map, job mode, job IDs
- Wire material and diameter, qualified weld parameters, torch angles, stick-out
- Final fixture and table geometry, and the cell's operating limits
- NX version, CAM module, and **which postprocessor**. We have no real NX output yet; get a sample file before locking down the parser.
- Whether the toolpaths carry orientation data
- Whether KUKA.Sim (or something else) is available for validation

## Done for v1 means

On Windows, a user can: load an NX G-code file → see the 3D path with weld and travel moves told apart → set the work frame, torch orientation and weld settings → read warnings → export KRL plus a conversion report and the config used. The output then imports cleanly into a KUKA verification workflow.

Start with a reliable converter for **planar, constant-orientation** paths. Keep variable orientation, non-planar paths and reach/collision checking possible in the design, but don't build them yet.

## Open decisions for whoever builds this

- **Standalone converter vs a custom NX post** that writes KRL or an intermediate format directly. Weigh both; a standalone Windows app is the current preference but isn't required.
- Check existing tools (NX's own robotics and post tooling, RoboDK, KUKA.PRC, and others) before building everything from scratch. Free or low-cost options are preferred.
- Stack, GUI framework, data model, project layout, how big programs get split up, and arcs (native `CIRC` vs linearising) are all your call. Explain the reasoning.

## Minimal test input (made-up format, not real NX output)

```gcode
G21
G90
G0 X10 Y10 Z5
G1 Z1 F600
M100        ; deposition start (temporary ARC3D marker)
G1 X50 Y10 F600
G1 X50 Y50
G1 X10 Y50
G1 X10 Y10
M101        ; deposition stop
G0 Z5
```

Expected result: a rapid approach, a descent, one weld-on event, four welded linear moves making a square, one weld-off event, then a retract.

## References

- KR 6 R1840-2 arc HW: https://my.kuka.com/s/product/kr-6-r18402-arc-hw/01t1i000001VnNFAA0?language=en_US
- KUKA System Software: https://www.kuka.com/en-de/products/robot-systems/software/system-software/kuka_systemsoftware
- Fronius TPS/i interface signals: https://manuals.fronius.com/html/4204260227/en-US.html
- Fronius TPS 400i manual: https://manuals.fronius.com/html/4204260114/en.html
- Original long-form spec: `C:\Users\joeoj\Downloads\Software Development Project_ ARC3D G-Code to KUKA KRL Converter.docx`. This brief replaces it. Go back to it only for detail.
