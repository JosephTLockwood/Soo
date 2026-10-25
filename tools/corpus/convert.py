"""Downloaded OBJ models -> STL in ./parts: Y up in the file -> Z up, largest size 150 mm, base at Z 0."""
import math, sys
from pathlib import Path
import trimesh
here = Path(sys.argv[1])
for f in sorted((here / "download").glob("*.obj")):
    m = trimesh.load(f, force="mesh", process=True)
    m.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0]))
    m.apply_scale(150.0 / max(m.extents))
    m.apply_translation(-m.bounds[0] * [0, 0, 1] - [m.centroid[0], m.centroid[1], 0])
    m.export(here / "parts" / f"{f.stem}.stl")
    print(f"{f.stem}: {len(m.faces)} faces, size {m.extents.round(1)}, watertight {m.is_watertight}")
