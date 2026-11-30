# Packs: your own robot, torch and cell in Soo

A **pack** adds a robot, a torch or a cell layout to Soo without changing any code. It is one
file, `<id>.soopack`. You make packs from STEP files with a separate tool (`tools/make_pack.py`)
and import them in the app. Soo itself only reads finished packs, so the app does not need a
CAD kernel.

> **Nothing in a pack is verified on the real cell.** A robot, torch or cell taken from a pack
> is always status **Mock**, with a note naming the pack. Measure and confirm the values on the
> robot before you set anything to Verified (see `MAKING_CONFIG_REAL.md`).

- [What a pack is](#what-a-pack-is)
- [Making a pack, step by step](#making-a-pack-step-by-step)
- [Recipes](#recipes)
- [Using a pack in Soo](#using-a-pack-in-soo)
- [What Soo checks when you import](#what-soo-checks-when-you-import)
- [Format reference](#format-reference)

## What a pack is

A `.soopack` is a zip file with:

- `manifest.json`: what the pack is (kind, id, name, source) and its numbers;
- zero or more `.glb` meshes (glTF 2.0 binary) that the 3D view draws.

Nothing else is allowed in it: no folders, no other file types.

| kind | what it adds | where you use it |
|---|---|---|
| `robot` | kinematics (Soo's dims), joint limits, joint speeds, collision radii, and optionally a 3D model per link | Robot group → **Change robot…** |
| `torch` | the torch's nominal TCP on the flange, its collision capsules, and optionally a 3D model | Tool (TCP) section or Robot group → **Choose torch…** |
| `cell` | collision boxes in robot base (ROBROOT) coordinates, and optionally a display mesh of the cell | Cell geometry section → **Import cell…** |

Soo stores imported packs in your user data folder, next to `settings.json`:
`%APPDATA%\arc3d-krl\library\<kind>\<id>\`. Nothing is written into the app.

## Making a pack, step by step

You need the source code checkout of Soo and Python (once). `gmsh` is a free mesher; only the
pack tool uses it.

1. **Set up once** (in a PowerShell window, in the Soo folder):

   ```powershell
   python -m venv .venv
   .venv\Scripts\python -m pip install -e ".[dev]" gmsh
   ```

2. **Get the STEP file.** For a robot: the vendor's STEP model of the arm alone, drawn in a known
   pose (KUKA's models are in HOME, A1..A6 = 0, -90, 90, 0, 0, 0). For a torch: the torch stack alone.
   For a cell: the whole cell assembly, with the robot placed in it.

3. **Look inside the STEP file** to find the names you need for the recipe:

   ```powershell
   .venv\Scripts\python -I tools\step_inventory.py C:\path\to\robot.step
   ```

   It prints the product tree, each part's solids ("bodies") and their positions in mm.

4. **Copy an example recipe** from `tools\pack_recipes\` and edit it (a text editor is enough):
   `kr6_r1840_2_arc_hw.toml` (robot), `fronius_mtb500i.toml` (torch), `arc3d_cell.toml` (cell).
   Give the pack a new `id` (lowercase letters, digits and `_`). Copy the robot's numbers from
   its **datasheet**; never guess them. See [Recipes](#recipes).

5. **Make the pack:**

   ```powershell
   .venv\Scripts\python -I tools\make_pack.py robot C:\path\to\robot.step my_robot.toml
   .venv\Scripts\python -I tools\make_pack.py torch C:\path\to\torch.step my_torch.toml
   .venv\Scripts\python -I tools\make_pack.py cell  C:\path\to\cell.step  my_cell.toml
   ```

   The pack is written to `build\packs\<id>.soopack` (`--out` to choose another folder). Meshing a
   robot takes 1–3 minutes. If anything does not add up, the tool stops and says why: a solid that
   belongs to no link, a joint axis that misses its link, a flange that is not where the dims put it,
   a value Soo would refuse. Fix the recipe and run it again.

6. **Import it in Soo** (see below), check it in the 3D view, and keep the `.soopack` file: you can
   give it to others, and they import it the same way.

`make_pack.py export` writes Soo's own cell robot, torch and `[cell]` boxes as packs
(`build\packs\*_pack.soopack`), as working examples of the format.

## Recipes

A recipe is a small TOML file with what a STEP file cannot say. All lengths are mm, angles degrees.

### Robot recipe

```toml
[pack]
id = "my_robot"                      # unique; not one of Soo's built-in ids
name = "KR 6 R1840-2 arc HW (from STEP)"
source = "KR_6_R1840-2_arc_HW_V01.step; dims, limits, speeds: KUKA datasheet 0000-355-822 V3.1"

[robot]
arc = true                           # optional: arc-welding variant (a picker tag)
reach_mm = 1840                      # optional: rated reach
dims_mm = { d1 = 425.0, a1 = 170.0, a2 = 810.0, a3 = 210.0, d4 = 837.0, d6 = 80.0 }
joint_limits_deg = [[-170, 170], [-185, 65], [-119, 181], [-165, 165], [-115, 140], [-350, 350]]
max_speed_deg_s = [220, 210, 270, 430, 430, 628]   # optional: without it the joint speed check is off
home_joints = [0, -90, 90, 0, 0, 0]                # optional
link_radius_mm = "auto"              # or { base = .., upper_arm = .., forearm = .., wrist = .. }; optional

[step]
product = "KR_6_R1840-2_arc_HW_V01"  # one part with many solids: [links] names its solids;
                                     # leave it out to name products (an assembly, one product per link)
cad_pose_deg = [0, -90, 90, 0, 0, 0] # the pose the robot is drawn in
cad_frame = { x = 0, y = 0, z = 0, a = 0, b = 0, c = 0 }   # the STEP frame in ROBROOT
mesh = { size_min = 3.0, size_max = 40.0, curvature = 10 }
budget = 24000                       # triangles in the pack

[links]                              # which solids turn with which axis
base_link = ["Body8", "Body6", "Body7", "Body9"]
link_1 = ["Body1"]
link_2 = ["Body3"]
link_3 = ["Body2"]
link_4 = ["Body10"]
link_5 = ["Body4"]
link_6 = ["Body5"]

[ignore]
solids = []                          # solids to leave out (cables, labels, ...)
```

**Robot dims.** Soo models a KUKA-style arm: offset arm plus spherical wrist. With the arm in HOME
(upper arm up, forearm forward), `d1` is the height of the A2 axis above the base underside, `a1`
the A2 axis offset forward of A1, `a2` A2 → A3, `a3` the A4 axis offset above A3, `d4` A3 → wrist
centre along the forearm, `d6` wrist centre → flange face. They are on KUKA's datasheet workspace
drawing. Arms that don't fit this model (7 axes, offset wrists) can't be packed.

**Link assignment.** `link_1` turns with A1, `link_2` with A2 and so on; `base_link` never moves,
`link_6` is the flange. A name matches a solid name, a product name, or `product/solid`. Every solid
must be in exactly one link or in `[ignore]`.

**What the tool checks for a robot:** the chain built from your dims gives back exactly those dims
and reproduces Soo's kinematics at 204 poses (< 0.1 mm / 0.01°); each joint axis passes through its
link's mesh; the flange link's outer face lies on the flange plane (within 2 mm). `"auto"` radii
are the 95th percentile of the mesh around Soo's capsules at HOME, labelled `auto` in the pack.

### Torch recipe

```toml
[pack]
id = "my_torch"
name = "Fronius MTB 500i W R/45/L209/H107 (from STEP)"
source = "Weld_Torch.step; TCP = modelled wire tip. NOT A MEASURED TCP"

[step]
torch_in_flange = { x = 0, y = 0, z = 0, a = 0, b = 0, c = -90 }  # the STEP frame on the flange
mount = "adapter on the flange spigot, pins in the flange holes"     # optional text
dark_parts = ["Z0158881_S"]          # optional: parts drawn dark
mesh = { size_min = 0.5, size_max = 8.0, curvature = 12 }
budget = 4000

[tcp]
mode = "wire_tip"                    # the free end of the one thin rod in the file (the modelled wire)
wire_part = "260911_181116"          # optional: the rod's product name
torch_axis = "+X"                    # tool +X along the wire (KUKA's usual convention)
# mode = "given"                     # KUKA's $FLANGE frame (Z out of the flange); written to the pack as given
# frame = { x = 107, y = 0, z = 306.6, a = 0, b = -45, c = 0 }

[capsules]
mode = "auto"                        # 2-3 capsules fitted along the torch, labelled auto
count = 3
# mode = "given"
# list = [{ name = "body", a = [0, 0, 0], b = [0, 0, 100], radius = 58 }, ...]   # $FLANGE frame too
```

`torch_in_flange` says where the STEP's own frame sits in the flange frame (flange frame: origin
at the flange face centre, X out of the face). `wire_tip` puts the TCP at the end of the wire
farther from the flange, tool X along the wire, tool Y as close to flange Y as possible. Auto
capsules follow the vertex centroid of the torch from the flange to where the wire leaves it, and
are sized so every mesh vertex in front of the flange face is inside one.

### Cell recipe

```toml
[pack]
id = "my_cell"
name = "ARC3D cell (from Cell_ASM.step)"
source = "Cell_ASM.step; boxes in the robot part frame (ROBROOT assumed)"

[step]
robot = "KR_6_R1840-2_arc_HW_V01"    # product or instance name of the robot: its frame is ROBROOT
# robroot_in_robot = { x = 0, y = 0, z = 0, a = 0, b = 0, c = 0 }   # if ROBROOT is not the part frame

[[boxes]]                            # one collision box per entry
name = "Weld table (top + legs)"
match = ["Weldtable.asm"]            # product or instance names; the box covers all of them

[[boxes]]
name = "Pedestal"
match = ["Pedstal_ASM"]

[mesh]                               # optional display mesh (drawn translucent, not checked)
include = ["Weldtable.asm", "Pedstal_ASM"]
size_max = 150.0
budget = 30000
```

Use `--no-mesh` for boxes only (fast). Each box is the axis-aligned bounding box of the matched
parts, turned into robot base coordinates through the robot's placement in the assembly.

## Using a pack in Soo

- **Robot:** Robot group → **Change robot…** → **Import robot pack…**. Imported robots are in the
  **Custom** group with a `custom` tag. Choose one like any other robot; `[robot]` becomes Mock.
  Hover a custom robot and click the bin to remove it (Soo refuses while the config uses it).
- **Torch:** **Choose torch…** in the Tool (TCP) section or the Robot group → **Import torch pack…**.
  Choosing a torch sets `[tool] torch_model` and the collision capsules. The TCP frame is only
  replaced when you switch on *Also set the TCP to this torch's nominal TCP* (the TCP from CAD is
  not a measured TCP). `[tool]` becomes Mock.
- **Cell:** Cell geometry section → **Import cell…**. Soo shows what would change: boxes added,
  removed and changed (with the numbers, in mm). **Apply to [cell]** writes the boxes (status Mock,
  a note naming the pack); **Cancel** changes nothing. A cell pack with a display mesh draws it
  translucent in the 3D view.
- Importing the same file twice is harmless. A *different* pack with an id you already have asks
  before it replaces the old one. An id that is one of Soo's built-in robots or torches is refused.
- In the browser (development) the import buttons open a file picker instead of the Windows dialog.
- A config that names an imported robot, torch or cell (`catalog_id`, `torch_model`, `[cell]
  pack_id`) only opens where that pack is imported: copy the `.soopack` file along with the config.

## What Soo checks when you import

Packs come from other people, so Soo treats every pack as untrusted and refuses it with a list of
**every** reason it found:

- **The file:** at most 50 MB, at most 16 files, each mesh at most 30 MB unpacked, 50 MB unpacked
  in all, no suspicious compression ratios (zip bombs).
- **The names:** only `manifest.json` and plain `*.glb` names: no folders, no absolute paths, no
  `..`, no backslashes, no symbolic links, no encrypted entries, no zip inside a zip.
- **The manifest:** valid JSON with finite numbers only (no NaN or Infinity), known keys only,
  `format_version` 1, a safe id, one-line names, an ISO date, every mesh it names present and no
  file it doesn't name.
- **Robot:** dims, joint limits, speeds, home position and radii pass the same checks as the
  `[robot]` section, within sane ranges; the mesh chain must reproduce Soo's kinematics from the
  pack's dims (HOME, zeros, limit corners and 200 random poses, < 0.1 mm / 0.01°), so the 3D model
  moves exactly like the robot that is checked; mesh nodes must be links of that chain.
- **Torch:** TCP frame, torch axis and capsules pass the same checks as the `[tool]` section; the
  mesh has a `torch` node.
- **Cell:** boxes pass the `[cell]` checks (min < max, finite), lie within 100 m of ROBROOT and have
  unique names.
- **Every mesh:** a real glTF 2.0 binary (magic, version, length, JSON chunk), self-contained (no
  external or `data:` references).
- **The id:** not a built-in robot or torch id. Stored packs are checked again when Soo starts;
  one that was edited on disk and no longer passes is not used.

## Format reference

`manifest.json`, format version 1. Every object rejects keys it does not list.

```jsonc
{
  "format_version": 1,
  "kind": "robot",                       // "robot" | "torch" | "cell"
  "id": "my_robot",                      // [a-z0-9][a-z0-9_]{1,63}; not a built-in id
  "name": "KR 6 R1840-2 arc HW (from STEP)",   // one line, <= 100 characters
  "source": "where the numbers come from",     // one line, <= 500 characters
  "created": "2026-10-21",               // ISO date (or date-time)
  "created_by": { "tool": "tools/make_pack.py", "version": "0.2.0" },
  "notes": ["optional one-line notes"],  // optional, <= 20
  "robot": { ... }                       // exactly one block, named like "kind"
}
```

**robot** (the same fields as a `robots/catalog.json` entry):

| key | type | |
|---|---|---|
| `dims_mm` | `{d1, a1, a2, a3, d4, d6}` mm | required; d1, a2, d4 > 0; a1, d6 >= 0; within ±10 000 |
| `joint_limits_deg` | 6 × `[min, max]` | required; min < max, within ±720 |
| `max_speed_deg_s` | 6 numbers > 0, <= 3600 | optional |
| `home_joints` | 6 numbers inside the limits | optional |
| `link_radius_mm` | `{base?, upper_arm?, forearm?, wrist?, torch?}` >= 0, <= 2000 | optional |
| `link_radius_method` | text | optional |
| `family`, `arc`, `reach_mm` | text, bool, number | optional (picker display) |
| `urdf` | the mesh chain (below) | with `meshes` |
| `meshes` | `{file, triangles?, bytes?, cell_mm?, dense_triangles?}` | with `urdf` |

`urdf` is the chain the 3D view poses the link meshes with, in mm and radians:
`{root, root_in_base: {xyz_mm, rpy}, joints: [{name, parent, child, xyz_mm, rpy, axis | null}],
joint_map: 6 × {sign: ±1, offset_deg}}`. Exactly 6 movable joints (non-null axis) in order A1..A6,
each joint's parent defined before it, ending at a link named `flange`. URDF joint value (rad) =
sign × KUKA value + offset. The `.glb` has one top-level node per link, named like the link, in
that link's frame.

**torch** (the same fields as a `robots/torches.json` entry):

| key | type | |
|---|---|---|
| `flange_convention` | `"kuka"` | required: `tcp` and `capsules` are in KUKA's $FLANGE frame (Z out of the flange); anything else is refused |
| `tcp` | `{x, y, z, a, b, c}`, flange frame, mm / KUKA ABC deg | required; within 2000 mm |
| `torch_axis` | `"+X"`…`"-Z"`: the tool axis along the wire | required |
| `capsules` | 1–8 × `{name, a: [x,y,z], b: [x,y,z], radius}`, flange frame | optional (none: centre line) |
| `capsule_method`, `tcp_method`, `mount` | text | optional |
| `torch_frame_in_flange` | `{x, y, z, a, b, c}` | optional (information) |
| `meshes` | `{file, ...}`: `.glb` with a node `torch`, flange frame, mm | optional |

**cell**:

| key | type | |
|---|---|---|
| `frame` | `"ROBROOT"` | required |
| `boxes` | 1–200 × `{name, min: [x,y,z], max: [x,y,z]}`, mm, unique names | required |
| `boxes_method` | text | optional |
| `mesh` | `{file, ...}`: `.glb` in ROBROOT, mm | optional (display only) |

### Example: a cell pack

```json
{
 "format_version": 1,
 "kind": "cell",
 "id": "arc3d_cell_pack",
 "name": "ARC3D cell boxes",
 "source": "mock_cell.toml [cell] (status mock), exported by tools/make_pack.py",
 "created": "2026-10-21",
 "created_by": {"tool": "tools/make_pack.py", "version": "0.2.0"},
 "cell": {
  "frame": "ROBROOT",
  "boxes": [
   {"name": "Weld table (top + legs)", "min": [874.8, -863.6, -473.1], "max": [1484.4, 50.8, 419.1]},
   {"name": "Pedestal", "min": [-306.3, -304.8, -469.9], "max": [303.3, 304.8, 0.0]}
  ],
  "boxes_method": "NOMINAL FROM CAD, NOT VERIFIED"
 }
}
```

### Example: a torch pack (manifest)

```json
{
 "format_version": 1,
 "kind": "torch",
 "id": "my_torch",
 "name": "My torch",
 "source": "my_torch.step by tools/make_pack.py. NOT A MEASURED TCP",
 "created": "2026-10-21",
 "created_by": {"tool": "tools/make_pack.py", "version": "0.2.0"},
 "torch": {
  "flange_convention": "kuka",
  "tcp": {"x": 107.0, "y": 0.0, "z": 306.6, "a": 0.0, "b": -45.0, "c": 0.0},
  "torch_axis": "+X",
  "capsules": [{"name": "body", "a": [0, 0, 0], "b": [0, 0, 100], "radius": 58}],
  "meshes": {"file": "visual.glb"}
 }
}
```

The app side is `src/arc3d_krl/packs.py`; the API is in `docs/API.md` ("Packs").
