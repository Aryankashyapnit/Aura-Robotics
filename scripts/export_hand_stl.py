"""
Generates genuine binary STL CAD inspection meshes for the redesigned AURA MK-09
opposing-finger robotic hand assembly directly from canonical parametric dimensions.
Does NOT fabricate STEP solid files (STEP requires CadQuery/OpenCASCADE).
"""

import os
import struct
from typing import List, Tuple

OUT_STL = os.path.join(os.path.dirname(__file__), "..", "public", "models", "aura-hand-assembly.stl")

Vec3 = Tuple[float, float, float]
Tri = Tuple[Vec3, Vec3, Vec3]


def _box_triangles(cx: float, cy: float, cz: float, hx: float, hy: float, hz: float) -> List[Tri]:
    x0, x1 = cx - hx, cx + hx
    y0, y1 = cy - hy, cy + hy
    z0, z1 = cz - hz, cz + hz
    v = [
        (x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
        (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1),
    ]
    faces = [
        (0, 2, 1), (0, 3, 2),  # -Z
        (4, 5, 6), (4, 6, 7),  # +Z
        (0, 1, 5), (0, 5, 4),  # -Y
        (2, 3, 7), (2, 7, 6),  # +Y
        (0, 4, 7), (0, 7, 3),  # -X
        (1, 2, 6), (1, 6, 5),  # +X
    ]
    return [(v[a], v[b], v[c]) for a, b, c in faces]


def _normal(t: Tri) -> Vec3:
    a, b, c = t
    ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
    vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
    nx = uy * vz - uz * vy
    ny = uz * vx - ux * vz
    nz = ux * vy - uy * vx
    ln = (nx * nx + ny * ny + nz * nz) ** 0.5 or 1.0
    return (nx / ln, ny / ln, nz / ln)


def export_hand_stl(path: str = OUT_STL) -> str:
    tris: List[Tri] = []
    # Wrist actuator housing
    tris.extend(_box_triangles(0.0, 0.0, 0.012, 0.026, 0.026, 0.012))
    # Palm chassis (128mm x 72mm x 28mm)
    tris.extend(_box_triangles(0.0, 0.0, -0.014, 0.064, 0.036, 0.014))
    # 4-finger bank (4 segmented fingers along Y, mounted at X = -0.062)
    for fi, fy in enumerate((-0.0225, -0.0075, 0.0075, 0.0225)):
        tris.extend(_box_triangles(-0.062, fy, -0.056, 0.010, 0.0065, 0.032))
        tris.extend(_box_triangles(-0.058, fy, -0.086, 0.010, 0.0062, 0.025))
    # Opposable thumb assembly (mounted at X = +0.062)
    tris.extend(_box_triangles(0.062, 0.0, -0.056, 0.010, 0.024, 0.032))
    tris.extend(_box_triangles(0.058, 0.0, -0.086, 0.010, 0.030, 0.025))

    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    header = b"AURA MK-09 Opposing Hand CAD Inspection Mesh (Binary STL)".ljust(80, b"\x00")[:80]
    with open(path, "wb") as f:
        f.write(header)
        f.write(struct.pack("<I", len(tris)))
        for t in tris:
            n = _normal(t)
            f.write(struct.pack("<12fH", *n, *t[0], *t[1], *t[2], 0))
    return f"{path} ({len(tris)} triangles)"


if __name__ == "__main__":
    print("Exported STL:", export_hand_stl())
