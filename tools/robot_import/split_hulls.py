#!/usr/bin/env python3
"""Replace a single convex collision hull of a concave plate by thin slabs along the robot's length.

    python tools/robot_import/split_hulls.py            # Apollo's weapon uprights (Dec 2026)

One hull over a low plate with a tall upright fills the air between them. The robots' build_*.py cut slabs themselves;
this is for when the CAD isn't at hand (the Apollo STL): the slabs are cut from the visual mesh, clipped to the old
hull, which came from the full-detail CAD.
Needs the old single hulls in models/meshes: it does nothing if they are already gone.
"""
import pathlib

import numpy as np
import trimesh

MODELS = pathlib.Path(__file__).resolve().parents[2] / "models"


def split(mesh_dir, visuals, hull, n, robots, overlap=0.0005, tol=0.0004):
    d = MODELS / "meshes" / mesh_dir
    if not (d / f"{hull}.stl").exists():
        print(f"{hull}: already split")
        return
    old = trimesh.load(d / f"{hull}.stl")
    P = np.vstack([m.vertices if k else trimesh.sample.sample_surface(m, 600000, seed=0)[0]
                   for m in (trimesh.load(d / v) for v in visuals) for k in (0, 1)])
    off = np.einsum("ij,ij->i", old.face_normals, old.triangles_center)
    lo, hi = old.bounds
    P = P[np.all((P > lo - tol) & (P < hi + tol), axis=1)]
    P = P[(P @ old.face_normals.T - off).max(1) < tol]
    e, names = np.linspace(lo[0], hi[0], n + 1), []
    for j in range(n):
        s = P[(P[:, 0] >= e[j] - overlap) & (P[:, 0] <= e[j + 1] + overlap)]
        names.append(f"{hull}_{j}" if hull[-1].isdigit() else f"{hull}{j}")
        trimesh.Trimesh(s, process=False).convex_hull.export(d / f"{names[-1]}.stl")
    for r in robots:
        f = MODELS / "robots" / r / "robot.json"
        t = f.read_text()
        assert t.count(f'"{hull}"') == 1, (r, hull)
        i = t.index(f'"{hull}"')
        indent = t[t.rfind("\n", 0, i) + 1:i]
        sep = ",\n" + indent if not indent.strip() else ", "
        f.write_text(t.replace(f'"{hull}"', sep.join(f'"{x}"' for x in names)))
    (d / f"{hull}.stl").unlink()
    print(f"{hull} -> {n} slabs")


if __name__ == "__main__":
    for side in ("col_upright_l", "col_upright_r"):        # the same cut build_apollo.py makes
        split("apollo", ["apollo_body_white.stl"], side, 8, ("apollo",))
