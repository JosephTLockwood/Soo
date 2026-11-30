# Making the cell config real

Soo ships with `mock_cell.toml`: example values, CAD measurements and guesses, all marked
MOCK. This is how to replace them with real ones. Work through the sections in the order
below; later steps depend on earlier ones (the BASE needs a calibrated TCP, and so on).

> Menu paths on the smartPAD differ between KSS versions (and iiQKA.OS2 is different again).
> Treat the paths below as pointers and follow the KUKA operating instructions for your
> controller. Calibration is done by someone trained on the robot, in T1, with the cell's
> safety procedures. Soo never changes the robot; it only stores the numbers.

## 0. Set up a real config file in Soo

1. In Soo: **Open config…** (the folder icon in the Cell config header) →
   `config/cell.template.toml` from the source checkout (every section `unknown`), or keep
   the mock and use **Save as…** to make a copy (e.g. `config/cell_lssu.toml`). With only
   `Soo.exe` there is no template file: use **Save as…**.
2. Fill sections in as values become available. A filled-in but unmeasured value stays
   **Mock**. Only a value measured or confirmed on the real cell becomes **Verified**.
3. Marking a section Verified asks who verified it and when. A verified section is locked:
   to change it, set it back to Mock first, or verify the new value again.
4. **Save.** Soo reopens the last config at start-up. Commit the file to the repo so every
   change is tracked and reviewable.

## 1. Values measured on the robot

| Order | Section | What to do | Where the number comes from |
|---|---|---|---|
| 1 | **Tool (TCP)** | Fit the torch with the wire cut to the planned stick-out (CTWD). Run KUKA's tool calibration: **XYZ 4-point** for the tip position, then **ABC 2-point** (or ABC World) for the direction. | The resulting TOOL_DATA[n]: X, Y, Z, A, B, C. With ABC 2-point the tool **+X** is the torch's working direction, so `torch_axis = "+X"`. The 45° neck is captured in A/B/C. Don't use the catalogue "209 mm". |
| 2 | **Tool load** | Determine mass, centre of gravity and inertia of torch + CrashBox + hosepack: KUKA.LoadDataDetermination if installed, otherwise manufacturer data. | LOAD_DATA[n]. This matters for the robot's own collision detection and dynamics, not just for Soo. |
| 3 | **Base (table)** | With the calibrated TCP, run **Base 3-point** on the weld table: origin, a point on +X, a point in the XY plane. | BASE_DATA[n]: X, Y, Z, A, B, C. |
| 4 | **Work frame** | Decide where NX's part zero sits on the table or plate (fixture corner, plate corner). Touch it with the TCP while the new BASE is active. | The position shown on the smartPAD, in BASE coordinates. Usually only X, Y, Z; A/B/C stay 0 if the part is square to the table. |
| 5 | **Home position** | Jog to a safe start and end pose clear of the table, or use the controller's existing HOME. | Axis values A1–A6 (the $AXIS_ACT readout, or HOME in `$config.dat`). |
| 6 | **Torch orientation** | Agree the torch angle with the weld procedure (straight down to start). Jog the TCP to a test point with the torch at that angle. | The A, B, C the smartPAD shows for that pose in the table BASE. Soo's 3D view and robot check show whether it's sensible. |
| 7 | **Cell geometry** | Touch table corners, the pedestal and reamer edges with the TCP (BASE 0 = world), or confirm the CAD values with a tape. | Box min and max corners in robot base coordinates. Add clamps and fixtures as extra boxes. |

## 2. Values confirmed from documents or decisions

| Section | Source | Who |
|---|---|---|
| **Robot model** | Start with **Change robot…** in the sidebar's Robot group (or **Choose from library…** in this section) and pick the installed model (check the type plate; our cell's KR 6 R1840-2 arc HW is the "ARC3D cell" entry: dims from the cell CAD matching KUKA datasheet 0000-355-822 V3.1, limits and speeds from that datasheet, 3D meshes from the cell CAD because KUKA's ROS set doesn't include it). That fills in dims, joint limits and speeds and keeps the section **Mock**. Then confirm before setting Verified: dimensions against the KUKA datasheet or iiQWorks.Sim's robot model (and `docs/cell_cad_findings.md` §8); **joint limits against the controller's software limits ($SOFTN_END / $SOFTP_END)**, which can be tighter than the library's nominal ranges, so edit them to match; max joint speeds against the datasheet. Editing the dims after choosing turns off the robot meshes in the 3D view (they would no longer fit). Also confirm the A1/A4/A6 sign conventions against the smartPAD readout (jog A1 +, see which way it turns). | Team plus KUKA documentation |
| **Deposition markers** | The NX post owner confirms which codes mark deposition start and stop. Verify by running a real NX file through Soo. | NX / CAM lead |
| **Speeds** | The qualified weld procedure's travel speed range (weld min/max) plus the team's chosen travel speeds. Also `regrip_axis_percent` (1-100, % of the axis speeds for the joint moves Soo adds: the first point's posture and regrips between beads). It has no field in the app and is not in the template: add it to the `[speeds]` section of the `.toml` in a text editor. Without it a program that needs a regrip cannot be exported. | Welding lead, team |
| **Torch angles and overhang** | `[deposition]`: the largest torch tilt, the lead/lag angle and the steepest overhang per weld position (flat, horizontal, vertical-up, overhead), from the weld procedure. Unknown: the slicer keeps the torch vertical. | Welding lead |
| **Bead size** | Lay test beads with the qualified parameters and measure width and height with calipers. Set clearance as the team prefers. | Welding lead |
| **Work volume** | The usable plate area and maximum build height, in work-frame coordinates. | Team |
| **Weld interface** | Stays **Mock** until the KUKA ↔ Fronius interface is decided and Soo's production weld output exists (see ROADMAP.md). | Team / sponsor |

## 3. Check it in Soo after each change

- The 3D view: does the robot sit where it really sits relative to the table? Is the torch
  pointing the right way?
- Load `examples/square.gcode` and a real part: the robot check should pass, and the joint
  angles in the Robot panel should match what the smartPAD shows at the same point
  (spot-check one or two points by jogging there in T1).
- The KRL header lists which sections are still MOCK or UNKNOWN.

## 4. What verified config does and doesn't unlock

All sections verified removes those lines from **"Why production export is blocked"**.
Production export stays blocked until the remaining items exist and are validated: the
real weld on/off output, the planned approach from HOME, and validation of the parser
against a real NX file. Even then, every new program goes through simulation, a dry run in
T1 with the arc disabled, and a single bead on scrap before real use.
