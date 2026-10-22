# Cell CAD findings: `Cell_ASM.step`

> **ALL NUMBERS ARE NOMINAL FROM CAD. NONE ARE CALIBRATED.**
> Do not use any value here as a BASE, TCP or $ROBROOT for production. Measure it on the real cell first.

- Source: `C:\Users\joeoj\Downloads\Cell_ASM.step`, 220 MB, AP214 (`AUTOMOTIVE_DESIGN`), written by ST-Developer v20.2 from "Autodesk Translation Framework v15.15.0.0", time stamp 2026-10-21T16:40:56-04:00.
- Extracted with `python -I tools/step_inventory.py <path> [--json out.json]`. It reads 2,835,768 records in about 44 s.
- **World frame** means the top assembly (`Cell_ASM`) frame. Z is up. The floor is z = 0: the pallet and guard panels stand on it.
- **Robot frame** means the CAD origin of the `KR_6_R1840-2_arc_HW_V01` part. See §4 for how it relates to $ROBROOT.
- Rotations are written as the axes of the component frame, given in the parent or reference frame. The KUKA ABC column uses R = Rz(A)·Ry(B)·Rx(C).

## 1. Length unit: the file is in **INCH**, not mm

- All 90 `GEOMETRIC_REPRESENTATION_CONTEXT`s use `#2834453 = CONVERSION_BASED_UNIT('inch', LENGTH_MEASURE(25.4) × SI_UNIT(.MILLI.,.METRE.))` as their global length unit.
- `SI_UNIT(.MILLI.,.METRE.)` (#2834454) is used only as the base of that inch conversion. `SI_UNIT($,.METRE.)` (#2834455) is not referenced by any context.
- The uncertainty is 0.000393700787 in, which is 0.01 mm.
- The script converts every coordinate to mm (×25.4). All numbers below are mm after that conversion.

## 2. Product / assembly tree

The file has 89 PRODUCT / PRODUCT_DEFINITION entries, 166 NEXT_ASSEMBLY_USAGE_OCCURRENCEs (NAUOs) and 169 occurrences (paths).
- Every NAUO has a CDSR → RRWT → ITEM_DEFINED_TRANSFORMATION → AXIS2_PLACEMENT_3D chain.
- rep_1 is the child in all 166.
- All world rotations are proper (det = +1).
- There is one `MAPPED_ITEM`, used only by a `STYLED_ITEM` for presentation. It is not geometry.

Some parts are named only by timestamp. Each STEP `PRODUCT` has an *id* and a *name*. The names in the brief are the ids:

| PRODUCT id | PRODUCT name |
|---|---|
| `PfenF3589BD1kn0l` | `KR_6_R1840-2_arc_HW_V01` |
| `RA_REAMER_V_EASY` | `ah0028` |
| `2026-09-14-00-52-17-957` | `Robot_Controller` |
| `2026-09-14-00-57-37-630` | `SmartPad-2__simple` |
| `2026-09-14-01-12-59-613` | `ax0025` |
| `260911_181116` | `260911_181116 (1)` (assembly of 8) |
| `260911_181116_1` | `260911_181116` (single small body) |
| `260911_181514` | `260911_181514` (assembly of 3) |

The tree below lists the top-level children of `Cell_ASM` (16):

```
Cell_ASM
├─ Guarding / door (6 top-level occurrences, ~140 sub-occurrences: mesh panels, posts,
│   corner brackets, foot pads, slide-gate latch/handle/padlock hardware, trolley wheels, track)
│   A2212252PL - 1350 x 2300:1 (door/slide-gate wall, 20 children), A110120 panel :3 and :4 (corner posts),
│   A12036 - 2700 x 2300 :1 :2 :3 (mesh walls)
├─ KR_6_R1840-2_arc_HW_V01:1         single part, 10 unnamed solids "Body1".."Body10"
├─ ah0028:1  [RA_REAMER_V_EASY]       single part, 4 solids
├─ 260911_181116 (1):1                torch stack (8 children)
│   Z0158881_S, Z0146436_S, Z0175000_S, Z0134684_3D_EXPORT_S, BZ0009_MUTTER_S,
│   Z0212469_SLEEVE_M8X1_5_S, Z0146786_S, 260911_181116 (Ø1.2 × 17.0 mm rod)
├─ 260911_181514:1                    COORDSYS_S, AID016_S, AE0021_S
├─ Pallet:1
├─ Pedstal_ASM:1                      Pedstal_Middle, Pedstal_TOP, Pedstal_Bottom, Pedstal_Gussets ×4, Bottom_Gussets ×4
├─ Weldtable.asm:1                    Weldtable_Top, Weldtable_Legs ×4
├─ Robot_Controller:1                 single part, 47 bodies
├─ SmartPad-2__simple:1
└─ ax0025:1                           single part, 8 bodies
```

No product name or solid name mentions A1…A6, base, wrist or flange. The solids are named only `Body1`, `Body2` and so on.

## 3. Key components (world frame, mm)

The bounding boxes are approximate. Each one is built from the B-rep vertices plus the extents of circular edges, then mapped to world through the box's 8 corners. All key components are axis-aligned, so this mapping adds no error. Bulges of B-splines and ellipses between vertices are not included.

| Component | World origin (x, y, z) | Axes x / y / z in world | KUKA ABC (deg) | World bbox min → max | Size |
|---|---|---|---|---|---|
| KR_6_R1840-2_arc_HW_V01 (robot) | (1752.61, −750.83, 596.90) | (0,−1,0) / (1,0,0) / (0,0,1) | (−90, 0, 0) | (1498.4, −1837.8, 596.9) → (1944.0, −365.8, 2156.1) | 445.6 × 1472.0 × 1559.2 |
| Pedstal_ASM | (1752.60, −749.30, 146.05) | world-aligned | (0, 0, 0) | (1447.8, −1054.1, 127.0) → (2057.4, −444.5, 596.9) | 609.6 × 609.6 × 469.9 |
| Weldtable.asm | (1346.20, −1930.40, 727.07) | world-aligned | (0, 0, 0) | (889.0, −2235.2, 123.8) → (1803.4, −1625.6, 1016.0) | 914.4 × 609.6 × 892.2 |
| Weldtable_Top | (1346.20, −1930.40, 1006.47) | world-aligned | (0, 0, 0) | (889.0, −2235.2, 904.9) → (1803.4, −1625.6, 1016.0) | 914.4 × 609.6 × 111.1 |
| ah0028 [RA_REAMER_V_EASY] | (722.30, −746.62, 127.00) | (0,1,0) / (−1,0,0) / (0,0,1) | (90, 0, 0) | (612.3, −906.6, 127.0) → (898.4, −636.6, 1152.0) | 286.1 × 270.0 × 1025.0 |
| 260911_181116 (1) (torch stack) | (1751.92, −1823.25, 2042.16) | (0,−1,0) / (0,0,1) / (−1,0,0) | (−90, 0, 90) | (1694.4, −2130.3, 1934.7) → (1809.4, −1758.0, 2099.7) | 115.0 × 372.3 × 164.9 |
| 260911_181514 (incl. COORDSYS_S) | (1844.04, −726.44, 1950.72) | (0,−1,0) / (0,0,1) / (−1,0,0) | (−90, 0, 90) | (1656.1, −893.9, 1836.7) → (1930.5, −542.9, 2169.5) | 274.4 × 351.0 × 332.8 |
| COORDSYS_S | (1844.04, −726.44, 1950.72) | (0,−1,0) / (0,0,1) / (−1,0,0) | (−90, 0, 90) | no geometry (frame only) | n/a |
| Pallet | (1346.20, −1346.20, 0.00) | (0,1,0) / (−1,0,0) / (0,0,1) | (90, 0, 0) | (533.4, −2351.1, 0.0) → (2159.0, −341.3, 127.0) | 1625.6 × 2009.8 × 127.0 |
| Robot_Controller | (802.38, 635.52, 241.30) | (0,1,0) / (−1,0,0) / (0,0,1) | (90, 0, 0) | (−627.6, 42.0, 1.5) → (930.4, 1343.4, 1044.5) | 1558.0 × 1301.4 × 1043.0 |
| SmartPad-2__simple | (−180.37, −2831.66, 1509.53) | (−0.574,−0.819,0) / (0,0,1) / (−0.819,0.574,0) | (−125, 0, 90) | (−293.1, −3000.9, 1301.1) → (−23.6, −2693.3, 1668.0) | 269.5 × 307.6 × 366.9 |
| ax0025 | (1536.44, 305.82, 278.64) | (0,1,0) / (0,0,1) / (1,0,0) | (90, 0, 90) | (952.3, 17.9, −0.3) → (2072.2, 710.9, 1394.7) | 1119.9 × 693.0 × 1395.0 |

**Guarding.** The mesh walls and door wall enclose roughly x 73 → 2684 and y −2683.5 → −15.5, which is about 2611 × 2668 mm inside. The panels are about 2470–2505 mm tall.
- The door / slide-gate hardware (`A2212252PL`) is on the x ≈ 0 wall.
- `Robot_Controller` and `ax0025` (y > +17 mm) are outside the guarding.
- `SmartPad` is outside the guarding too, near the (0, −2773) corner.

## 4. Robot model and $ROBROOT

The robot is one rigid part, and the STEP has no joints. §8 recovers the joint axes and the pose from the geometry. The following comes from the per-body boxes, in the robot frame:
- **Footprint.** The vertices at z < 1 mm span x ±152.3 and y ±152.3: a 304.6 mm square centred on the CAD origin. The base underside is at local z = 0.
- **A1 axis.** Many circles in the base body (Body8) and in the rotating body (Body1) are centred exactly on local (0, 0) with their axis along Z. Radii are about 155–195 mm.
- **Pose.** The arm lies in the plane y ≈ 0 and reaches toward local **+X**. The overall local box is x −385…1087, y −254…191, z 0…1559.
- **A6 flange (inferred).** Body5 is a Ø72 cylinder with a Ø50–51 bore on the axis y = 0, z = 1445 along X. Its outer face is at **local x = 1087.0**. That puts the flange centre at robot (1087.0, 0, 1445.0) in this pose.

**$ROBROOT.** The CAD origin is at the bottom of the base, on the A1 axis, with Z up and X toward the arm. That matches the location and orientation convention of KUKA $ROBROOT, but I cannot confirm that the two coincide:
- The STEP carries no KUKA frame metadata.
- The axis geometry in §8 indicates A1 = 0, so +X is the A1 = 0 arm direction. The *sign* convention of A1 cannot be read from CAD.
- **The robot sits 1.53 mm off the pedestal centre** along robot X (world y −750.83 vs −749.30).

## 5. Robot base → weld table top (nominal)

| Item | World | Robot frame |
|---|---|---|
| Robot base origin | (1752.61, −750.83, 596.90) | (0, 0, 0) |
| Table top surface Z | 1016.00 (40.000 in) | **+419.10** |
| Table top centre | (1346.20, −1930.40, 1016.00) | **(1179.57, −406.41, 419.10)** |
| Table top corners | x 889.0…1803.4, y −2235.2…−1625.6 | x 874.77…1484.37, y −863.61…50.79 |
| Table top size | 914.4 × 609.6 (36 × 24 in), plate 9.53 thick, total depth 111.1 | n/a |

- The table axes are world axes. In the robot frame, table +X = robot +Y and table +Y = robot −X.
- A world-aligned frame at the centre of the table top is therefore **{X 1179.57, Y −406.41, Z 419.10, A 90, B 0, C 0}** relative to the CAD robot frame. This is NOMINAL FROM CAD and NOT CALIBRATED.
- The top has **216 through-holes of Ø16.0 mm** on a **50.8 mm (2 in)** grid of 18 × 12. The grid is offset (+1.6, −1.6) mm from the top centre.

## 6. Other components

**Pedestal**
- It stands on the pallet top (z 127.0) and its top face is at z 596.9. **Height 469.9 mm.**
- Bottom plate: 609.6 × 609.6 × 19.05.
- Column: Ø273.1 (10.75 in) × 431.8.
- Top plate: 437.8 × 406.4 × 19.05, centred at world (1752.6, −749.3).
- Pedestal top face to floor: 596.9 mm.

**Reamer (`ah0028`, id `RA_REAMER_V_EASY`)**
- The modelled unit includes its stand: 270 × 286 × 1025 mm.
- Its origin is on the pallet top at world (722.30, −746.62, 127.00), which is **robot (−4.21, −1030.31, −469.90)**. Its top is at robot z ≈ +555.1.
- Its robot-frame box spans x −114.2…155.8, y −1140.3…−854.2.

**COORDSYS_S**
- It has no geometry: one AXIS2_PLACEMENT_3D at its own origin.
- It is a child of `260911_181514`, with an identity placement at that subassembly's origin.
- In world it is at (1844.04, −726.44, 1950.72), with axes x = (0,−1,0), y = (0,0,1), z = (−1,0,0).
- In the robot frame it is at **(−24.39, 91.43, 1353.82)**, with x = +X_r, y = +Z_r, z = −Y_r.
- What it references is unknown. It sits above the robot base, at the top rear of the arm in this pose.

**Torch stack `260911_181116 (1)`**
- Its origin is at robot **(1072.43, −0.69, 1445.26)**, and its x axis is +X_r, along the flange axis in this pose. So the torch is mounted **at the A6 flange**, but the fit is not exact:
  - The origin is **14.57 mm behind the flange face** (x 1087.0).
  - It is 0.69 mm and 0.26 mm off the flange axis.
  - The first part (`Z0158881_S`, Ø89.5) spans robot x 1064.4…1116.9, so it overlaps the flange body by about 22.6 mm.
- The parts are stacked along torch x: Z0158881_S at −4.0, Z0146436_S (Ø115) at 44.5, Z0175000_S at 57.5, Z0134684_3D_EXPORT_S at 85.6 and BZ0009_MUTTER_S at 104.3. The neck parts (sleeve M8×1.5, Z0146786_S Ø25 × 61) are rotated 45°.
- `260911_181116` is a Ø1.2 × 17.0 mm rod. It looks like a wire stick-out model.
  - It starts where `Z0146786_S` starts, at torch-frame (294.58, −94.98, 0), and points the opposite way.
  - Its free end is at torch-frame **(306.60, −107.00, 0)**, which is robot (1379.03, −0.69, 1338.26). In this pose it points at 45° down and forward: (0.707, 0, −0.707) in the robot frame.
  - The −107.00 matches the "H107" in the torch designation numerically. **This is not a TCP.** The brief requires a measured TCP.

**`260911_181514`**
- It contains AE0021_S (260.5 × 228.8 × 274.4) and AID016_S (341.0 × 152.5 × 171.5).
- In the robot frame it spans x −207.9…143.1, y −96.5…177.9, z 1239.8…1572.6, which puts it on the upper arm in this pose.
- What it is: unknown.

**Pallet**
- 2009.8 × 1625.6 × 127.0 mm, on the floor.
- The pedestal, table and reamer all stand on it.

## 7. Uncertain / needs confirmation

1. **Units.** The STEP declares **inch**, but the brief says mm. Any other tool that imports this file must honour the unit. Confirm that the Inventor source was really modelled in inch, and that no part was scaled on import.
2. **Robot pose.** The model is one rigid part with no joint data, and the solids are unnamed. The pose and the body roles in §8 are inferred from geometry only. A4 and A6 angles cannot be determined (see §8).
3. **$ROBROOT.** The CAD origin matches KUKA's $ROBROOT convention (base underside, on A1, Z up, X forward) only by geometric inference. Whether the vendor model's origin equals KUKA's $ROBROOT is unknown.
4. **Robot vs pedestal.** The robot is 1.53 mm off the pedestal centre. Treat the cell placement as a designer's nominal value, not as-built.
5. **Torch at the flange.** It is offset 14.57 mm axially and 0.7 mm laterally, and overlaps the flange model by about 22.6 mm. The CAD mating is not exact. *Resolved in §10 from the torch's own mounting features: the torch frame origin belongs on the flange face.* Whether a CrashBox is modelled is unknown.
6. **Torch stack identity.** The Z-number parts are not identified. They are probably the Fronius MTB 500i stack, but nothing in the file names them as Fronius.
7. **Wire stick-out rod.** Its 17 mm length and its end point are CAD values only. They are **NOT a TCP**.
8. **Unknown items.** `260911_181514` (AE0021_S, AID016_S, COORDSYS_S), `ax0025` (1120 × 693 × 1395, outside the guarding) and the contents of `Robot_Controller` (47 bodies, 1558 × 1301 × 1043) are all unknown.
9. **Small CAD defects:**
   - The weld table legs start at z 123.82, 3.18 mm (1/8 in) inside the pallet top at 127.0.
   - `ax0025` reaches 0.3 mm below the floor.
   - The hole grid is offset (+1.6, −1.6) mm from the table-top centre.
   - The names `Pedstal_Gussets` (z 146–362, at the bottom) and `Bottom_Gussets` (z 451–578, at the top) are swapped relative to where the parts are.
10. **Bounding boxes.** They are approximate (see §3). Edge-less surfaces and spline bulges are not bounded.
11. **Table height.** The table-top height (1016.0 mm above the floor, 419.1 mm above the robot base) is nominal and depends on the floor, pallet and pedestal as-built.

## 8. Robot kinematics (nominal from CAD)

> **NOMINAL FROM CAD — NOT VERIFIED.** These are measured from the vendor STEP geometry, not taken from a KUKA datasheet or the controller's machine data. Do not use them for anything safety-relevant until they are checked against KUKA documentation or the controller.

**Method.** I used `python -I tools/step_inventory.py <file> --axes KR_6_R1840-2_arc_HW_V01`.
- For each solid, it groups every CIRCLE, CYLINDRICAL_, CONICAL_, TOROIDAL_ and SPHERICAL_SURFACE by its axis line, matched sign-agnostically within 0.5 mm.
- A joint is taken to be an axis line where coaxial bearing and housing features (radius about 20–200 mm, many features) appear on **two adjacent solids**.
- All values are in the CAD robot frame: origin at the base underside on A1, X forward, Z up, in mm.

**Link identification**

| Solid | Box (robot frame, mm) | Joint axes found on it | Role |
|---|---|---|---|
| Body8 | x −254.8…157.8, y ±157.4, z 0…237 | A1 (62 features, r 50–198, on the Z axis) | Base (fixed) |
| Body1 | x −185…276, z 212…532 | A1 circles; A2 (186 features, r 19–135) | A1 carousel |
| Body3 | x 55…251, z 347…1300 | A2 (26, r 25–130) and A3 (25, r 25–120) | Upper arm (link 2) |
| Body2 | x 83…357, z 1125…1542 | A3 (165, r 19–126) and A4 (25, r 24–101, axial x 47…375) | Arm / A3 housing (link 3) |
| Body10 | x 241…1068.5, z 1345…1559 | A4 (98, r 26–97, axial x 241…1000) and A5 (26, r 25–108) | Forearm (rotates with A4) |
| Body4 | x 954…1081, z 1392…1500 | A5 (17, r 25–54) and A6 (79, r 24–52, axial x 1007…1081) | A5 wrist |
| Body5 | x 1033…1087, Ø72, bore Ø50 | A6 only (20, r 25–36); face at x 1087; 12 × Ø4 holes on a Ø58 pitch circle | A6 flange |
| Body6, Body7, Body9 | x −385…−190, z 0…204 | small features, axes tilted 3° | Base-mounted accessories (connectors / energy supply?), not links |

**Joint axes in the model pose** (point on the axis + direction, robot frame)

| Axis | Point | Direction | Evidence |
|---|---|---|---|
| A1 | (0, 0, 0) | (0, 0, 1) | Base and carousel circles on the Z axis; footprint square centred on it |
| A2 | (170.0, 0, 425.0) | (0, 1, 0) | Shared by Body1 and Body3 |
| A3 | (170.0, 0, 1235.0) | (0, 1, 0) | Shared by Body3 and Body2 |
| A4 | (x, 0, 1445.0) | (1, 0, 0) | Shared by Body2 and Body10 |
| A5 | (1007.0, 0, 1445.0) | (0, 1, 0) | Shared by Body10 and Body4 |
| A6 | (x, 0, 1445.0) | (1, 0, 0) | Shared by Body4 and Body5 |

Precision is about ±0.5 mm (the grouping tolerance). The direction components are 0 or 1 to better than 1e-4.

**Pose of the model.** The evidence matches KUKA's usual home pose: **A1 = 0, A2 = −90°, A3 = +90°, A5 = 0**.
- The arm lies in the XZ plane and points toward +X.
- A2 and A3 are at the same x (170), so the upper arm is **vertical**. That is A2 = −90° in KUKA's convention, not A2 = 0.
- A4 is horizontal at z 1445, so the forearm is horizontal.
- The A6 axis is collinear with the A4 axis, so A5 is straight.
- **A4 and A6 angles cannot be determined.** With A5 horizontal, A4 could be 0 or 180, and the 12-hole flange pattern is symmetric.

**Derived parameters** (KUKA style, robot base frame)

| Param | Value (mm) | How derived | Confidence |
|---|---|---|---|
| d1 | **425** | A2 height above base underside (A2 z − 0) | High |
| a1 | **170** | A1 axis → A2 axis, horizontal | High |
| a2 | **810** | A2 → A3 (1235 − 425, upper arm vertical) | High |
| a3 | **210** | A3 axis ⟂ A4 axis offset (1445 − 1235) | High |
| d4 | **837** | A3 → wrist centre along the forearm (1007 − 170) | High |
| d6 | **80** | Wrist centre → flange face (1087 − 1007) | High; the face position comes from Body5 vertices and circles at x = 1087.0 |

**Spherical wrist.** A4 (y = 0, z = 1445, along X) and A5 (x = 1007, z = 1445, along Y) intersect at **(1007, 0, 1445)**. A6 is collinear with A4 in this pose, so the wrist is spherical to within the 0.5 mm tolerance. The wrist centre is (1007, 0, 1445).

**Cross-checks**
- **Maximum reach to the wrist centre**, with the arm stretched: a1 + a2 + √(a3² + d4²) = 170 + 810 + 862.94 = **1842.94 mm**. KUKA quotes 1843 mm. ✔ This check is independent of how the values were derived.
- **Flange forward kinematics at (0, −90, 90, 0, 0, 0)**: (a1 + d4 + d6, 0, d1 + a2 + a3) = **(1087, 0, 1445)**. This equals the measured flange. ✔ It is only a consistency check, because both come from the same geometry.
- **Flange face**: centre at (1087.0, 0, 1445.0) in the robot frame, normal **+X** in this pose. In world coordinates the centre is (1752.61, −1837.83, 2041.90) and the normal is world −Y.

**Link envelope radii (for capsule collision models), CAD home pose**

How these were measured:
- The point set is every B-rep vertex plus 25 samples along every circular edge (full circles included).
- Radius is the perpendicular distance to the stated axis.
- The percentiles are taken over these sample points. They are not area-weighted, so treat p95 as a rough "main body" size and **max** as the true enclosing radius.
- Axial range is along the axis, in robot-frame coordinates.

| Link (solids) | Axis | r max | r p95 | r p99 | Axial extent |
|---|---|---|---|---|---|
| Base (Body8) | A1 (Z through 0,0) | 256.8 | 239.7 | 249.7 | z 0…237.0 |
| A1 carousel (Body1) | A1 | 293.3 | 233.6 | 264.7 | z 212.0…532.0 |
| **Base + carousel (Body1+Body8)** | A1 | **293.3** | **235.6** | 263.1 | **z 0…532.0 (height 532.0)** |
| Base accessories (Body6, 7, 9) | A1 | 390.9 | 310.3 | 354.1 | z 1.9…203.7 (rear, x −385…−190) |
| **Upper arm (Body3)** | A2→A3 line (x 170, y 0, vertical) | **238.3** | **221.0** | 233.3 | z 347.0…1300.2 (A2 425 → A3 1235) |
| **Forearm (Body2+Body10)** | A4 (y 0, z 1445, along X) | **324.2** | **275.4** | 309.3 | x 82.8…1068.5 (A3 x 170 → wrist centre 1007) |
| of which Body2 (A3 housing) | A4 | 324.2 | 288.7 | 313.2 | x 82.8…357.0 |
| of which Body10 (forearm tube) | A4 | 147.1 | 130.6 | 133.8 | x 241.0…1068.5 |
| Body2 about its own A3 axis | A3 (Y through x 170, z 1235) | 316.7 | 217.0 | 294.0 | y −254.2…190.7 |
| **Wrist (Body4+Body5)** | A4/A6 (y 0, z 1445) | **70.0** | **56.4** | 60.4 | x 954.4…1087.0 (wrist centre 1007 → flange 1087) |

Notes:
- **The forearm radius is dominated by Body2.** Body2 is the A3 housing and hangs about 210 mm below the A4 axis around A3. A single capsule about A4 would be about 2× the size of the forearm tube (Body10: 147 max).
- Better fit: a capsule for Body10 about A4, plus a capsule or cylinder for Body2 about A3.
- The upper arm is not centred on the A2→A3 line. Body3 spans y −238.2…−61.9, offset to one side, so its radius about that line is set by the offset.
- Body1 about the A2 axis: r max 399.6, p95 348.3.
- These radii do **not** include the torch, hosepack, or the `260911_181514` parts on the upper arm.

**Uncertain / needs confirmation (kinematics)**
1. All values are measured from a vendor visual model. They should be confirmed against KUKA machine data or documentation, for example the KUKA.Sim or WorkVisual robot model.
2. The joint **sign conventions and zero offsets** cannot be read from CAD. Neither can the **axis limits** or velocities. "A2 = −90°, A3 = +90°" assumes KUKA's usual convention, in which A2 = 0 is the upper arm horizontal.
3. The A4 and A6 angles in the model are undetermined: A4 is 0 or 180, and A6 is unknown.
4. Body6, Body7 and Body9 are unidentified base accessories. They matter for collision, not kinematics.
5. Tolerance is ±0.5 mm from the grouping, and the CAD is nominal. The real robot has calibration offsets that this model does not capture.


## 9. Confirmation from the KUKA datasheet (added 2026-10-21)

KUKA's datasheet for the **KR 6 R1840-2 arc HW**, document **0000-355-822 V3.1 (11.04.2023)**, is
for article 355822, the robot named in the brief. Its workspace drawing labels the arm dimensions
425, 170, 810, 210, 837 and 80 mm: exactly d1, a1, a2, a3, d4 and d6 as measured from the CAD in §8.

The same datasheet gives the motion ranges and speeds now used in `config/mock_cell.toml`:

| Axis | Motion range | Speed (rated payload) |
|---|---|---|
| A1 | ±170° | 220 °/s |
| A2 | −185° / +65° | 210 °/s |
| A3 | −119° / +181° | 270 °/s |
| A4 | ±165° | 430 °/s |
| A5 | −115° / +140° | 430 °/s |
| A6 | ±350° | 628 °/s |

The joint limits used earlier (A2 −195/+40, A3 −115/+150, A4 ±185, A5 ±120) came from a reseller
listing and were wrong. Other datasheet facts: rated payload 6 kg (max 12.6 kg with reduced load
distances), repeatability ±0.04 mm, footprint 333.5 × 307 mm, approx. 175 kg, KR C5.

Still to confirm on the controller: the **software** limits ($SOFTN_END / $SOFTP_END), which may be
tighter than these mechanical ranges, and that the installed robot is this article.

## 10. Torch geometry from `Weld_Torch.step` (added 2026-10-21)

> **NOMINAL FROM CAD — NOT A MEASURED TCP.** The TCP below is the end of a wire *modelled* in the
> CAD. The brief requires a measured TCP (4-point XYZ + ABC on the robot). Use these values only
> as a starting point and as a cross-check.

**Source.** `Weld_Torch.step` is in mm. It is the same torch stack as `260911_181116 (1)` in `Cell_ASM.step`, with the same part frame and identical child placements. It was read with `tools/step_inventory.py --axes` and meshed with `tools/import_cell_cad.py`. The user identified it as a Fronius MTB 500i W R/45°/L209/H107 with CrashBox /i PAP XL, 1.2 mm contact tip and 1.2 mm wire. The STEP part numbers (Z0158881_S, Z0146436_S, …) are not mapped to Fronius article names in the file.

**Torch frame.** X runs along the torch body away from the robot. The neck bends towards −Y; Z is normal to the bend plane.

| Feature | Part | Evidence | Torch frame (mm) |
|---|---|---|---|
| Mounting face to the robot flange | `Z0158881_S` (adapter, Ø89.5) | Same pattern as the flange (Body5): 6 × Ø4 dowel pins protruding 4 mm on a Ø58 pitch circle (flange: 12 × Ø4 holes on Ø58), and a Ø65 × 4 mm counterbore (r 32.5) over the flange's r 32.5 spigot | adapter face x = −4.0; counterbore floor **x = 0** (the torch frame origin), on the X axis |
| Neck clamping shoulder | `Z0134684_3D_EXPORT_S` (neck) | Ø35 shoulder plane at its local z = 12 | x = 97.60 |
| Gas nozzle | `Z0146786_S` | Ø25 tube, Ø17 bore, 61 mm long, on the 45° axis | front face centre (294.58, −94.98, 0) |
| Contact tip (holder) | `Z0212469_SLEEVE_M8X1_5_S` | Tapers to the tip; ends at local x = 40.0 | front (294.58, −94.98, 0): **flush with the nozzle** |
| Wire | `260911_181116` | Ø1.20 × **17.00** mm rod, starting at the nozzle / contact-tip front | free end **(306.60, −107.00, 0)**, direction (0.7071, −0.7071, 0) |

**Catalogue cross-check.** From the neck shoulder plane (x 97.60) to the wire end, the distance is **209.00 mm along the torch axis** and **107.00 mm across it**. This matches the designation L209 / H107 exactly, with the wire's 17 mm stick-out included. The neck angle is 45°, matching R/45°.

**Stick-out.** The modelled wire is 17.0 mm long, from a contact tip that is flush with the nozzle. That makes the contact-tip-to-work distance 17 mm, and the nozzle-to-work distance also 17 mm (zero tip recess). Both are modelled values, not weld parameters.

**Torch on the flange, and the 14.57 mm offset in `Cell_ASM.step`.** The cell CAD places the torch frame origin 14.57 mm *behind* the flange face, and 0.69 mm / 0.26 mm off the A6 axis (§6). That makes the adapter overlap the flange body by about 22.6 mm. The torch's own mating features show where it belongs:
- the counterbore floor (torch x = 0) seats on the flange face (spigot top, robot x 1087 at HOME);
- the pins sit in the flange holes;
- the adapter axis is the A6 axis.

I therefore put the torch frame origin at the flange face centre, with torch X = flange X, and treat the cell assembly's 14.57 mm as an assembly error in `Cell_ASM.step`.
- The clocking about X is taken from the cell CAD at A6 = 0. Its torch axes in the robot frame are exactly x = +X, y = +Z, z = −Y, so the torch frame in the flange frame is **{X 0, Y 0, Z 0, A 0, B 0, C 90}** and the neck points to flange −Z.
- The 6-pin pattern is 60° symmetric, so the clocking is a CAD choice. Check it on the robot.
- A1 = 0 and the flange frame = ROBROOT axes at HOME (Soo's FK, validated against KUKA's URDFs).

**Nominal TCP (wire tip) relative to the FLANGE**, KUKA tool frame, tool +X = wire working direction (out of the contact tip), tool Y = flange Y:

| X | Y | Z | A | B | C |
|---|---|---|---|---|---|
| **306.60** | **0.00** | **−107.00** | **0.0** | **45.0** | **0.0** |

How the frame is built:
- Tool X = (0.7071, 0, −0.7071) in the flange frame, which is B = +45°.
- The rotation about the wire (C, together with the choice of tool Y) is a convention, not a measurement.
- Check against `Cell_ASM.step`: there the wire tip sits at robot (1379.03, −0.69, 1338.26) at HOME. That is flange-relative (292.03, −0.69, −106.74), which is the value above minus the 14.57 mm assembly offset and 0.69 / 0.26 mm lateral.

**Not applied.** `config/mock_cell.toml [tool] frame` is still the 400 mm straight placeholder. The robot check now warns **ROBOT_TORCH_TCP** while the TCP is more than 50 mm from the torch capsules (it is about 121 mm away).

**Collision capsules** (`[tool] torch_capsules`, flange frame, mm):
- **Radius:** the largest distance of the meshed vertices of the listed parts from the segment, rounded up to 1 mm.
- **Excluded:**
  - vertices behind the flange face (inside the hollow wrist);
  - the wire itself.

| Capsule | Parts | a | b | Radius (p95) |
|---|---|---|---|---|
| body (adapter, CrashBox?, torch body, neck nut) | Z0158881_S, Z0146436_S (Ø115), Z0175000_S, BZ0009_MUTTER_S | (0, 0, 0) | (100, 0, 0) | **58** (57.5) |
| neck (straight part, 75 mm-radius 45° bend, tube) | Z0134684_3D_EXPORT_S | (100, 0, 0) | (251.45, 0, −51.85) | **36** (26.5) |
| nozzle (+ contact tip) | Z0146786_S, Z0212469_SLEEVE_M8X1_5_S | (251.45, 0, −51.85) | (294.58, 0, −94.98) | **13** (12.4) |

How the robot check uses them:
- Each capsule is posed by the flange frame.
- The part of each capsule axis within 40 mm (cell boxes) or 15 mm (deposited beads) of the TCP is not checked, as before for the centre line.
- Without `torch_capsules`, the torch is still checked as its flange → TCP centre line.

**Uncertain / needs confirmation (torch)**
1. The TCP must be measured on the robot. These numbers only say where the CAD's modelled wire ends.
2. Clocking about the flange axis (C 90 of the torch on the flange): CAD assembly choice, check on the robot.
3. Which part is the CrashBox /i PAP XL is not stated in the file (Z0146436_S, Ø115, is the largest).
4. Part `Z0175000_S` extends 65 mm behind the flange face, into the hollow wrist. It is not in any capsule, and is left to the wrist capsule.
5. Stick-out, tip recess and wire diameter are modelled values, not weld parameters.

## 11. Robot 3D model for Soo (added 2026-10-21)

`tools/import_cell_cad.py` (dev-only, uses gmsh) builds the cell robot's catalog meshes from `KR_6_R1840-2_arc_HW_V01.step`, which is the same part as in `Cell_ASM.step`, in mm, HOME pose, with the same 10 solids.

**Link assignment** (from the joint axes on each solid, §8):

| Link | Solids |
|---|---|
| base | Body8 + Body6, Body7, Body9 |
| A1 | Body1 |
| A2 (upper arm) | Body3 |
| A3 (arm housing) | Body2 |
| A4 (forearm tube, turns with A4) | Body10 |
| A5 | Body4 |
| A6 (flange) | Body5 |

**Kinematic chain.** It is checked like KUKA's own models: it gives exactly d1 425, a1 170, a2 810, a3 210, d4 837, d6 80, and reproduces Soo's FK at 204 poses (max error 1e-12 mm / 2e-6°).

**Mesh.**
- 380,849 → **23,486 triangles**, 240 kB.
- Decimated by vertex clustering on a 16 mm grid (KUKA's models: about 8–10 mm), within the library's 24,000-triangle budget. Small details (screws, cable clips) are coarse.

**Torch mesh.** 322,522 → **3,971 triangles**, 36 kB, in the flange frame.

**Visual check.** In the app at HOME and at two path poses, the link meshes coincide with the capsule chain.
