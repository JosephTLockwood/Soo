"""Generated test parts (STL, mm, Z up, base at Z 0), each aimed at a failure mechanism of the
slicer tilt or the pose search. Written to ./parts/.

    python make_parts.py
"""
import math
from pathlib import Path

import numpy as np
import trimesh
from trimesh.creation import annulus, box, cone, cylinder, icosphere, revolve, torus

OUT = Path(__file__).parent / "parts"


def frustum_shell(r0, r1, h, wall=6.0, sections=96):
    """Thin-walled cone frustum (radius r0 at the bottom, r1 at the top): a leaning wall all round."""
    outer = [[r0, 0.0], [r1, h], [r1 - wall, h], [r0 - wall, 0.0], [r0, 0.0]]
    return revolve(np.array(outer)[::-1], sections=sections)


def solid_revolve(profile, sections=96):
    """Profile [[r, z], ...] from the axis at the bottom round to the axis at the top."""
    return revolve(np.array(profile), sections=sections)


def twisted_prism(w=60.0, h=120.0, twist_deg=90.0, n=60):
    """Square cross-section turning twist_deg over its height: the overhang direction rotates."""
    verts, faces = [], []
    sq = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * w / 2
    for k in range(n + 1):
        z = h * k / n
        a = math.radians(twist_deg * k / n)
        rot = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
        for p in sq @ rot.T:
            verts.append([p[0], p[1], z])
    for k in range(n):
        for j in range(4):
            a, b = 4 * k + j, 4 * k + (j + 1) % 4
            c, d = a + 4, b + 4
            faces += [[a, b, d], [a, d, c]]
    faces += [[0, 2, 1], [0, 3, 2]]
    t = 4 * n
    faces += [[t, t + 1, t + 2], [t, t + 2, t + 3]]
    m = trimesh.Trimesh(np.array(verts), np.array(faces), process=True)
    m.fix_normals()
    return m


def parts():
    yield "cone_out_30", frustum_shell(40, 40 + 80 * math.tan(math.radians(30)), 80)
    yield "cone_out_45", frustum_shell(40, 40 + 80, 80)
    yield "cone_out_60", frustum_shell(40, 40 + 60 * math.tan(math.radians(60)), 60)
    yield "cone_in_45", frustum_shell(100, 20, 80)  # leaning inward: no overhang on the outside
    yield "sphere_100", icosphere(subdivisions=4, radius=50).apply_translation([0, 0, 50])
    yield "hemisphere_bowl", solid_revolve([[0, 0], [15, 0]] + [[60 * math.sin(t), 60 - 60 * math.cos(t)]
                                                               for t in np.linspace(0.3, math.pi / 2, 20)] + [[54, 60], [0, 60]])
    yield "torus_flat", torus(major_radius=50, minor_radius=15).apply_translation([0, 0, 15])
    yield "cylinder_lying", cylinder(radius=30, height=120, sections=64).apply_transform(
        trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0])).apply_translation([0, 0, 30])
    yield "mushroom", trimesh.util.concatenate([cylinder(radius=12, height=60, sections=48).apply_translation([0, 0, 30]),
                                                cone(radius=55, height=40, sections=64).apply_transform(
                                                    trimesh.transformations.rotation_matrix(math.pi, [1, 0, 0])).apply_translation([0, 0, 100])])
    yield "pillars_6mm", trimesh.util.concatenate([cylinder(radius=3, height=40, sections=24).apply_translation([x, y, 20])
                                                   for x in (-40, 0, 40) for y in (-40, 0, 40)])
    yield "bridge", trimesh.util.concatenate([box([20, 20, 60]).apply_translation([-50, 0, 30]),
                                              box([20, 20, 60]).apply_translation([50, 0, 30]),
                                              box([120, 20, 10]).apply_translation([0, 0, 65])])
    yield "leaning_tube_30", annulus(r_min=20, r_max=26, height=100, sections=64).apply_translation([0, 0, 50]).apply_transform(
        trimesh.transformations.shear_matrix(math.radians(30), [1, 0, 0], [0, 0, 0], [0, 0, 1]))
    yield "twisted_prism_90", twisted_prism()
    yield "vase_flare", solid_revolve([[0, 0], [30, 0], [22, 30], [25, 60], [45, 100], [70, 130], [0, 130]])
    yield "wide_far_plate_overhang", trimesh.util.concatenate([box([30, 30, 40]).apply_translation([0, 0, 20]),
                                                               box([200, 30, 6]).apply_translation([0, 0, 43])])


def main():
    OUT.mkdir(exist_ok=True)
    for name, m in parts():
        if isinstance(m, trimesh.Trimesh):
            m = trimesh.Trimesh(m.vertices, m.faces, process=True)
        lo = m.bounds[0]
        m.apply_translation([0, 0, -lo[2]])
        m.export(OUT / f"{name}.stl")
        print(f"{name}: {len(m.faces)} faces, size {np.round(m.extents, 1)}, watertight {m.is_watertight}")


if __name__ == "__main__":
    main()
