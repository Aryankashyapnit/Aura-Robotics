r"""
Headless Blender 5.3.1 procedural CAD generator for AURA MK-01 humanoid robot.
Produces a high-detail articulated, Draco-compressed GLB at public/models/aura-mk01.glb
with lofted superellipse armor shells, multi-material PBR shading, harmonic-drive
actuators with flexspline rings and copper coil accents, contoured helmet + recessed
optical visor, articulated mechanical hands, sculpted feet, and 35 named joint pivots.

Run:
  "C:\Program Files\Blender Foundation\Blender 5.3\blender.exe" --background --python scripts/generate_aura_mk01.py
"""

import json
import math
import os

import bmesh
import bpy
from mathutils import Euler, Matrix, Vector

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.dirname(SCRIPT_DIR)
OUT_GLB = os.path.join(PROJECT_ROOT, "public", "models", "aura-mk01.glb")
OUT_MANIFEST = os.path.join(PROJECT_ROOT, "public", "models", "asset-manifest.json")


def clear_scene() -> None:
    bpy.ops.wm.read_factory_settings(use_empty=True)


def make_pbr_material(
    name: str,
    base_color: tuple[float, float, float, float],
    metallic: float = 0.0,
    roughness: float = 0.4,
    coat_weight: float = 0.0,
    coat_roughness: float = 0.12,
    emission_color: tuple[float, float, float, float] | None = None,
    emission_strength: float = 0.0,
) -> bpy.types.Material:
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    nt = mat.node_tree
    bsdf = nt.nodes.get("Principled BSDF")
    if bsdf is None:
        bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    bsdf.inputs["Base Color"].default_value = base_color
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Roughness"].default_value = roughness
    if "Coat Weight" in bsdf.inputs:
        bsdf.inputs["Coat Weight"].default_value = coat_weight
        bsdf.inputs["Coat Roughness"].default_value = coat_roughness
    if emission_color is not None and "Emission Color" in bsdf.inputs:
        bsdf.inputs["Emission Color"].default_value = emission_color
        bsdf.inputs["Emission Strength"].default_value = emission_strength
    return mat


def create_materials() -> dict[str, bpy.types.Material]:
    return {
        "titanium_white": make_pbr_material(
            "AURA_TitaniumWhite", (0.86, 0.88, 0.90, 1.0), metallic=0.14, roughness=0.26, coat_weight=0.35, coat_roughness=0.10
        ),
        "pearl_trim": make_pbr_material(
            "AURA_PearlTrim", (0.58, 0.62, 0.66, 1.0), metallic=0.45, roughness=0.30, coat_weight=0.18
        ),
        "slate_armor": make_pbr_material(
            "AURA_SlateArmor", (0.12, 0.14, 0.17, 1.0), metallic=0.40, roughness=0.36, coat_weight=0.12
        ),
        "graphite_joint": make_pbr_material(
            "AURA_GraphiteJoint", (0.075, 0.088, 0.105, 1.0), metallic=0.74, roughness=0.32
        ),
        "internal_alloy": make_pbr_material(
            "AURA_InternalAlloy", (0.42, 0.47, 0.53, 1.0), metallic=0.90, roughness=0.25
        ),
        "fastener_chrome": make_pbr_material(
            "AURA_FastenerChrome", (0.76, 0.80, 0.85, 1.0), metallic=0.96, roughness=0.15
        ),
        "visor_glass": make_pbr_material(
            "AURA_VisorGlass", (0.012, 0.016, 0.024, 1.0), metallic=0.20, roughness=0.04, coat_weight=1.0, coat_roughness=0.03
        ),
        "carbon_grip": make_pbr_material(
            "AURA_CarbonGrip", (0.05, 0.056, 0.064, 1.0), metallic=0.08, roughness=0.70
        ),
        "copper_coil": make_pbr_material(
            "AURA_CopperCoil", (0.74, 0.42, 0.16, 1.0), metallic=0.92, roughness=0.24
        ),
        "compute_pcb": make_pbr_material(
            "AURA_ComputePCB", (0.05, 0.18, 0.12, 1.0), metallic=0.30, roughness=0.38
        ),
        "status_led": make_pbr_material(
            "AURA_StatusLED",
            (0.46, 0.89, 0.30, 1.0),
            metallic=0.0,
            roughness=0.12,
            emission_color=(0.46, 0.89, 0.30, 1.0),
            emission_strength=2.2,
        ),
        "camera_lens": make_pbr_material(
            "AURA_CameraLens", (0.03, 0.14, 0.22, 1.0), metallic=0.85, roughness=0.06, coat_weight=1.0, coat_roughness=0.04
        ),
    }


def make_empty(name: str, parent: bpy.types.Object | None, location: tuple[float, float, float]) -> bpy.types.Object:
    obj = bpy.data.objects.new(name, None)
    obj.empty_display_type = "PLAIN_AXES"
    obj.empty_display_size = 0.04
    obj.location = location
    bpy.context.collection.objects.link(obj)
    if parent is not None:
        obj.parent = parent
    return obj


def finalize_mesh(
    name: str,
    bm: bmesh.types.BMesh,
    materials: list[bpy.types.Material],
    parent: bpy.types.Object,
    category: str,
    explode_vec: tuple[float, float, float],
    bevel_width: float = 0.0,
    bevel_segments: int = 2,
    edge_split_deg: float = 38.0,
) -> bpy.types.Object:
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    mesh = bpy.data.meshes.new(name + "_mesh")
    bm.to_mesh(mesh)
    bm.free()

    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    obj.parent = parent
    for mat in materials:
        obj.data.materials.append(mat)

    if bevel_width > 0.0:
        mod = obj.modifiers.new(name="Bevel", type="BEVEL")
        mod.width = bevel_width
        mod.segments = bevel_segments
        mod.limit_method = "ANGLE"
        mod.angle_limit = math.radians(30.0)

    for poly in obj.data.polygons:
        poly.use_smooth = True

    es = obj.modifiers.new(name="EdgeSplit", type="EDGE_SPLIT")
    es.split_angle = math.radians(edge_split_deg)

    obj["aura_category"] = category
    obj["aura_explode"] = list(explode_vec)
    return obj


# ---------------------------------------------------------------------------
# Precision CAD BMesh Primitives (Lofted Superellipses, Ribbed Rings, Pistons)
# ---------------------------------------------------------------------------

def _superellipse_ring(
    bm: bmesh.types.BMesh,
    cx: float,
    cy: float,
    z: float,
    rx: float,
    ry: float,
    power: float = 2.8,
    segments: int = 24,
    front_pinch: float = 1.0,
    back_pinch: float = 1.0,
    rot_z: float = 0.0,
) -> list[bmesh.types.BMVert]:
    """Creates a smooth superellipse cross-section ring at height z."""
    verts: list[bmesh.types.BMVert] = []
    cos_rz = math.cos(rot_z)
    sin_rz = math.sin(rot_z)
    exp = 2.0 / max(1.2, power)
    for i in range(segments):
        ang = (2.0 * math.pi * i) / segments
        ca = math.cos(ang)
        sa = math.sin(ang)
        lx = math.copysign(abs(ca) ** exp, ca) * rx
        ly = math.copysign(abs(sa) ** exp, sa) * ry
        # Optional anatomical tapering (-Y is front in Blender, +Y is back)
        if ly < 0:
            lx *= front_pinch
        else:
            lx *= back_pinch
        wx = cx + lx * cos_rz - ly * sin_rz
        wy = cy + lx * sin_rz + ly * cos_rz
        verts.append(bm.verts.new((wx, wy, z)))
    return verts


def add_lofted_shell(
    bm: bmesh.types.BMesh,
    stations: list[tuple[float, float, float, float, float, float]],
    segments: int = 24,
    mat_idx: int = 0,
    cap_bottom: bool = True,
    cap_top: bool = True,
    groove_indices: set[int] | None = None,
    groove_mat_idx: int = 1,
    front_pinch: float = 1.0,
    back_pinch: float = 1.0,
    transform: Matrix | None = None,
) -> None:
    """
    Lofts a smooth water-tight CAD shell across stations:
      (z, rx, ry, cx, cy, squircle_power)
    Supports recessed seam-groove bands assigned to `groove_mat_idx`.
    """
    rings: list[list[bmesh.types.BMVert]] = []
    for st in stations:
        z, rx, ry, cx, cy, p = st
        rings.append(_superellipse_ring(bm, cx, cy, z, rx, ry, p, segments, front_pinch, back_pinch))

    all_verts = [v for r in rings for v in r]

    for r_idx in range(len(rings) - 1):
        r0 = rings[r_idx]
        r1 = rings[r_idx + 1]
        is_groove = groove_indices is not None and r_idx in groove_indices
        f_mat = groove_mat_idx if is_groove else mat_idx
        for i in range(segments):
            j = (i + 1) % segments
            face = bm.faces.new([r0[i], r0[j], r1[j], r1[i]])
            face.material_index = f_mat

    if cap_bottom and len(rings) > 0:
        f_bot = bm.faces.new(list(reversed(rings[0])))
        f_bot.material_index = mat_idx
    if cap_top and len(rings) > 0:
        f_top = bm.faces.new(rings[-1])
        f_top.material_index = mat_idx

    if transform is not None:
        bmesh.ops.transform(bm, matrix=transform, verts=all_verts)


def add_box(
    bm: bmesh.types.BMesh,
    center: tuple[float, float, float],
    size: tuple[float, float, float],
    rot_euler: tuple[float, float, float] = (0.0, 0.0, 0.0),
    taper_top: tuple[float, float] = (1.0, 1.0),
    mat_idx: int = 0,
) -> None:
    sx, sy, sz = size[0] * 0.5, size[1] * 0.5, size[2] * 0.5
    tx, ty = taper_top
    verts = [
        bm.verts.new((-sx, -sy, -sz)),
        bm.verts.new((sx, -sy, -sz)),
        bm.verts.new((sx, sy, -sz)),
        bm.verts.new((-sx, sy, -sz)),
        bm.verts.new((-sx * tx, -sy * ty, sz)),
        bm.verts.new((sx * tx, -sy * ty, sz)),
        bm.verts.new((sx * tx, sy * ty, sz)),
        bm.verts.new((-sx * tx, sy * ty, sz)),
    ]
    faces = [
        (0, 3, 2, 1),
        (4, 5, 6, 7),
        (0, 1, 5, 4),
        (1, 2, 6, 5),
        (2, 3, 7, 6),
        (3, 0, 4, 7),
    ]
    for f in faces:
        face = bm.faces.new([verts[i] for i in f])
        face.material_index = mat_idx
    mat = Matrix.Translation(Vector(center)) @ Euler(rot_euler, "XYZ").to_matrix().to_4x4()
    bmesh.ops.transform(bm, matrix=mat, verts=verts)


def add_cylinder(
    bm: bmesh.types.BMesh,
    center: tuple[float, float, float],
    radius1: float,
    radius2: float,
    depth: float,
    segments: int = 24,
    rot_euler: tuple[float, float, float] = (0.0, 0.0, 0.0),
    mat_idx: int = 0,
) -> None:
    mat = Matrix.Translation(Vector(center)) @ Euler(rot_euler, "XYZ").to_matrix().to_4x4()
    res = bmesh.ops.create_cone(
        bm,
        cap_ends=True,
        cap_tris=False,
        segments=segments,
        radius1=radius1,
        radius2=radius2,
        depth=depth,
        matrix=mat,
    )
    if mat_idx != 0:
        vset = set(res["verts"])
        for f in bm.faces:
            if all(v in vset for v in f.verts):
                f.material_index = mat_idx


def add_sphere(
    bm: bmesh.types.BMesh,
    center: tuple[float, float, float],
    radius: float,
    scale: tuple[float, float, float] = (1.0, 1.0, 1.0),
    segments: int = 24,
    rings: int = 16,
    mat_idx: int = 0,
) -> None:
    mat = Matrix.Translation(Vector(center)) @ Matrix.Diagonal((scale[0], scale[1], scale[2], 1.0))
    res = bmesh.ops.create_uvsphere(
        bm,
        u_segments=segments,
        v_segments=rings,
        radius=radius,
        matrix=mat,
    )
    if mat_idx != 0:
        vset = set(res["verts"])
        for f in bm.faces:
            if all(v in vset for v in f.verts):
                f.material_index = mat_idx


def add_bolt_ring(
    bm: bmesh.types.BMesh,
    center: tuple[float, float, float],
    ring_radius: float,
    count: int,
    bolt_radius: float,
    bolt_depth: float,
    axis: str = "X",
    mat_idx: int = 0,
) -> None:
    for i in range(count):
        ang = (2.0 * math.pi * i) / count
        if axis == "X":
            pos = (center[0], center[1] + math.cos(ang) * ring_radius, center[2] + math.sin(ang) * ring_radius)
            rot = (0.0, math.pi * 0.5, 0.0)
        elif axis == "Y":
            pos = (center[0] + math.cos(ang) * ring_radius, center[1], center[2] + math.sin(ang) * ring_radius)
            rot = (math.pi * 0.5, 0.0, 0.0)
        else:
            pos = (center[0] + math.cos(ang) * ring_radius, center[1] + math.sin(ang) * ring_radius, center[2])
            rot = (0.0, 0.0, 0.0)
        add_cylinder(bm, pos, bolt_radius, bolt_radius * 0.88, bolt_depth, segments=8, rot_euler=rot, mat_idx=mat_idx)


def add_bolt_points(
    bm: bmesh.types.BMesh,
    points: list[tuple[float, float, float]],
    bolt_radius: float = 0.005,
    bolt_depth: float = 0.007,
    rot_euler: tuple[float, float, float] = (math.pi * 0.5, 0.0, 0.0),
    mat_idx: int = 0,
) -> None:
    for pt in points:
        add_cylinder(bm, pt, bolt_radius, bolt_radius * 0.86, bolt_depth, segments=8, rot_euler=rot_euler, mat_idx=mat_idx)


def add_harmonic_drum(
    bm: bmesh.types.BMesh,
    center: tuple[float, float, float],
    radius: float,
    width: float,
    axis: str = "X",
    housing_mat: int = 0,
    ring_mat: int = 1,
    coil_mat: int = 2,
    bolt_mat: int = 3,
    bolt_count: int = 8,
) -> None:
    """Multi-part machined harmonic drive rotary actuator drum with flange & copper stator ring."""
    rot = (0.0, math.pi * 0.5, 0.0) if axis == "X" else (math.pi * 0.5, 0.0, 0.0) if axis == "Y" else (0.0, 0.0, 0.0)
    # Main anodized drum body
    add_cylinder(bm, center, radius, radius, width, 28, rot, mat_idx=housing_mat)
    # Recessed inner flexspline / copper stator band
    add_cylinder(bm, center, radius * 1.03, radius * 1.03, width * 0.22, 28, rot, mat_idx=coil_mat)

    # Machined aluminum bearing collars & bolt circles on both ends
    for side_sign in (-1.0, 1.0):
        offset = side_sign * (width * 0.48)
        c_end = (
            center[0] + (offset if axis == "X" else 0.0),
            center[1] + (offset if axis == "Y" else 0.0),
            center[2] + (offset if axis == "Z" else 0.0),
        )
        add_cylinder(bm, c_end, radius * 0.84, radius * 0.78, width * 0.14, 24, rot, mat_idx=ring_mat)
        c_cap = (
            center[0] + (side_sign * width * 0.54 if axis == "X" else 0.0),
            center[1] + (side_sign * width * 0.54 if axis == "Y" else 0.0),
            center[2] + (side_sign * width * 0.54 if axis == "Z" else 0.0),
        )
        add_cylinder(bm, c_cap, radius * 0.42, radius * 0.42, width * 0.08, 18, rot, mat_idx=housing_mat)
        add_bolt_ring(bm, c_end, radius * 0.64, bolt_count, radius * 0.075, width * 0.12, axis=axis, mat_idx=bolt_mat)


# ---------------------------------------------------------------------------
# Sub-Assembly Builders (Preserving exact part_* names & pivot hierarchy)
# ---------------------------------------------------------------------------

def build_pelvis(parent: bpy.types.Object, mats: dict[str, bpy.types.Material]) -> None:
    # 1. Structural manifold bridging hip drives (X=+-0.105) & waist column (Z=+0.075)
    bm = bmesh.new()
    # Mat 0: internal_alloy, Mat 1: graphite_joint, Mat 2: fastener_chrome
    add_lofted_shell(
        bm,
        [
            (-0.048, 0.082, 0.052, 0, 0.0, 3.2),
            (-0.015, 0.112, 0.062, 0, 0.0, 3.2),
            (0.032, 0.106, 0.060, 0, 0.0, 3.2),
            (0.062, 0.068, 0.052, 0, 0.0, 2.2),
        ],
        segments=24,
        mat_idx=0,
    )
    for sx in (-1.0, 1.0):
        add_cylinder(bm, (sx * 0.095, 0, -0.010), 0.042, 0.042, 0.054, 24, (0, math.pi * 0.5, 0), mat_idx=1)
        add_bolt_ring(bm, (sx * 0.120, 0, -0.010), 0.028, 6, 0.0036, 0.008, axis="X", mat_idx=2)
    finalize_mesh(
        "part_pelvis_chassis",
        bm,
        [mats["internal_alloy"], mats["graphite_joint"], mats["fastener_chrome"]],
        parent,
        "Structural Frame",
        (0, 0, -0.05),
        0.0025,
    )

    # 2. Sculpted Front Pelvic Shield (Mat 0: titanium_white, Mat 1: slate_armor, Mat 2: pearl_trim)
    bm = bmesh.new()
    # Contoured central groin/pelvic fairing
    add_lofted_shell(
        bm,
        [
            (-0.064, 0.034, 0.024, 0, -0.052, 3.2),
            (-0.028, 0.060, 0.028, 0, -0.056, 3.4),
            (0.018, 0.098, 0.030, 0, -0.054, 3.6),
            (0.054, 0.104, 0.026, 0, -0.050, 3.4),
        ],
        segments=24,
        mat_idx=0,
        groove_indices={1},
        groove_mat_idx=1,
    )
    # Lateral hip crest trim plates
    for sx in (-1.0, 1.0):
        add_box(bm, (sx * 0.088, -0.026, 0.034), (0.048, 0.072, 0.044), rot_euler=(-0.12, sx * -0.22, 0), taper_top=(0.88, 0.85), mat_idx=2)
    finalize_mesh(
        "part_pelvis_front_plate",
        bm,
        [mats["titanium_white"], mats["slate_armor"], mats["pearl_trim"]],
        parent,
        "Body Panels",
        (0, -0.15, 0),
        0.0035,
    )

    # 3. Rear Pelvic Fairing (Mat 0: slate_armor, Mat 1: titanium_white)
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.048, 0.062, 0.022, 0, 0.055, 3.2),
            (0.005, 0.104, 0.026, 0, 0.058, 3.4),
            (0.052, 0.102, 0.024, 0, 0.052, 3.2),
        ],
        segments=24,
        mat_idx=0,
        groove_indices={0},
        groove_mat_idx=1,
    )
    finalize_mesh(
        "part_pelvis_rear_plate",
        bm,
        [mats["slate_armor"], mats["titanium_white"]],
        parent,
        "Body Panels",
        (0, 0.15, 0),
        0.003,
    )

    # 4. Pelvis Chrome Retention Fasteners
    bm = bmesh.new()
    add_bolt_points(
        bm,
        [
            (-0.068, -0.078, 0.034),
            (0.068, -0.078, 0.034),
            (-0.046, -0.082, -0.012),
            (0.046, -0.082, -0.012),
            (-0.070, 0.080, 0.028),
            (0.070, 0.080, 0.028),
        ],
        bolt_radius=0.0045,
    )
    finalize_mesh("part_pelvis_fasteners", bm, [mats["fastener_chrome"]], parent, "Mechanical Joints", (0, -0.22, 0))


def build_torso(parent: bpy.types.Object, mats: dict[str, bpy.types.Material]) -> None:
    # Waist pivot at world Z = 0.985; neck at Z_rel = 0.490; shoulder at X = +-0.225, Z_rel = 0.415
    # 1. Articulated Segmented Spine, Ribbed Abdominal Dampers & Flex Conduit
    bm = bmesh.new()
    # Mat 0: graphite_joint, Mat 1: internal_alloy, Mat 2: fastener_chrome
    for i in range(5):
        z = 0.016 + i * 0.032
        r_ring = 0.056 - i * 0.002
        add_lofted_shell(
            bm,
            [
                (z - 0.012, r_ring * 1.18, r_ring * 0.92, 0, 0.006, 2.8),
                (z, r_ring * 1.24, r_ring * 0.98, 0, 0.006, 2.8),
                (z + 0.012, r_ring * 1.18, r_ring * 0.92, 0, 0.006, 2.8),
            ],
            segments=22,
            mat_idx=0 if i % 2 == 0 else 1,
        )
    # Quad diagonal abdominal linear actuators (eliminates any waist gap!)
    for sx in (-1.0, 1.0):
        for sy, tilt in ((-0.042, 0.14), (0.046, -0.12)):
            add_cylinder(bm, (sx * 0.068, sy, 0.075), 0.015, 0.015, 0.155, 14, (tilt, sx * -0.14, 0), mat_idx=1)
            add_cylinder(bm, (sx * 0.068, sy, 0.055), 0.020, 0.020, 0.072, 14, (tilt, sx * -0.14, 0), mat_idx=0)
            add_sphere(bm, (sx * 0.058, sy, 0.005), 0.015, segments=12, rings=8, mat_idx=2)
    finalize_mesh(
        "part_spine_column",
        bm,
        [mats["graphite_joint"], mats["internal_alloy"], mats["fastener_chrome"]],
        parent,
        "Actuators",
        (0, 0.10, -0.04),
        0.0018,
    )

    # 2. Internal Machined Ribcage & Clavicular Bridge
    bm = bmesh.new()
    # Mat 0: internal_alloy, Mat 1: graphite_joint, Mat 2: copper_coil
    add_lofted_shell(
        bm,
        [
            (0.145, 0.102, 0.068, 0, 0.0, 3.0),
            (0.245, 0.132, 0.082, 0, 0.0, 3.2),
            (0.355, 0.154, 0.088, 0, 0.0, 3.2),
            (0.435, 0.138, 0.074, 0, 0.0, 3.0),
        ],
        segments=24,
        mat_idx=0,
        groove_indices={1},
        groove_mat_idx=1,
    )
    # Clavicular crossbeam spanning out to shoulders (X = +-0.225, Z_rel = 0.415)
    add_lofted_shell(
        bm,
        [
            (0.382, 0.165, 0.054, 0, 0.0, 3.0),
            (0.415, 0.210, 0.050, 0, 0.0, 3.0),
            (0.445, 0.145, 0.044, 0, 0.0, 2.8),
        ],
        segments=24,
        mat_idx=0,
    )
    for sx in (-1.0, 1.0):
        add_harmonic_drum(
            bm, (sx * 0.186, 0.0, 0.415), radius=0.044, width=0.054, axis="X", housing_mat=1, ring_mat=0, coil_mat=2, bolt_mat=0, bolt_count=6
        )
    finalize_mesh(
        "part_torso_chassis",
        bm,
        [mats["internal_alloy"], mats["graphite_joint"], mats["copper_coil"]],
        parent,
        "Structural Frame",
        (0, 0, 0.03),
        0.0025,
    )

    # 3. Conceptual 48V Power Pack Enclosure
    bm = bmesh.new()
    # Mat 0: slate_armor, Mat 1: copper_coil, Mat 2: internal_alloy
    add_lofted_shell(
        bm,
        [
            (0.115, 0.086, 0.050, 0, 0.022, 3.4),
            (0.195, 0.094, 0.056, 0, 0.024, 3.4),
            (0.275, 0.088, 0.050, 0, 0.022, 3.4),
        ],
        segments=20,
        mat_idx=0,
    )
    for rz in (-0.042, 0.0, 0.042):
        add_box(bm, (0, 0.079, 0.195 + rz), (0.125, 0.008, 0.012), mat_idx=1)
    for sx in (-1.0, 1.0):
        add_cylinder(bm, (sx * 0.072, 0.055, 0.235), 0.010, 0.010, 0.05, 12, (math.pi * 0.5, 0, 0), mat_idx=2)
    finalize_mesh(
        "part_battery_enclosure",
        bm,
        [mats["slate_armor"], mats["copper_coil"], mats["internal_alloy"]],
        parent,
        "Power System",
        (0, 0.20, -0.04),
        0.0025,
    )

    # 4. Central AI & Control Compute Core (Mat 0: compute_pcb, Mat 1: internal_alloy, Mat 2: copper_coil)
    bm = bmesh.new()
    add_box(bm, (0, -0.030, 0.305), (0.145, 0.064, 0.118), mat_idx=0)
    for ix in range(-5, 6):
        add_box(bm, (ix * 0.012, -0.065, 0.305), (0.005, 0.014, 0.098), mat_idx=1)
    add_box(bm, (0, -0.063, 0.305), (0.090, 0.008, 0.036), mat_idx=2)
    finalize_mesh(
        "part_compute_core",
        bm,
        [mats["compute_pcb"], mats["internal_alloy"], mats["copper_coil"]],
        parent,
        "Computing Module",
        (0, -0.16, 0.04),
        0.0018,
    )

    # 5. Sculpted Segmented Front Chest Armor (Mat 0: titanium_white, Mat 1: slate_armor, Mat 2: pearl_trim)
    bm = bmesh.new()
    # Contoured V-taper sternum + pectoral carapace (with recessed dark seam channel!)
    add_lofted_shell(
        bm,
        [
            (0.155, 0.098, 0.042, 0, -0.066, 3.2),
            (0.215, 0.114, 0.052, 0, -0.072, 3.2),
            (0.245, 0.116, 0.050, 0, -0.076, 3.0),
            (0.258, 0.110, 0.045, 0, -0.074, 3.0),
            (0.295, 0.144, 0.058, 0, -0.080, 3.2),
            (0.370, 0.156, 0.060, 0, -0.078, 3.4),
            (0.415, 0.142, 0.052, 0, -0.068, 3.2),
            (0.440, 0.105, 0.038, 0, -0.054, 2.8),
        ],
        segments=28,
        mat_idx=0,
        groove_indices={2, 3},
        groove_mat_idx=1,
        front_pinch=0.94,
    )
    # Bilateral trapezius / clavicle wing fairings sweeping over shoulder mounts
    for sx in (-1.0, 1.0):
        add_box(bm, (sx * 0.142, -0.032, 0.432), (0.112, 0.118, 0.028), rot_euler=(-0.10, sx * -0.22, sx * 0.08), taper_top=(0.82, 0.80), mat_idx=2)
        # Side chest air intake louvers
        for iz in range(3):
            add_box(bm, (sx * 0.128, -0.072, 0.305 + iz * 0.022), (0.034, 0.022, 0.008), rot_euler=(0.18, sx * -0.30, 0), mat_idx=1)
    finalize_mesh(
        "part_chest_armor_front",
        bm,
        [mats["titanium_white"], mats["slate_armor"], mats["pearl_trim"]],
        parent,
        "Body Panels",
        (0, -0.26, 0.06),
        0.004,
    )

    # 6. Contoured Dorsal Armor Backpack (Mat 0: titanium_white, Mat 1: slate_armor, Mat 2: pearl_trim)
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (0.160, 0.095, 0.036, 0, 0.075, 3.2),
            (0.235, 0.118, 0.048, 0, 0.086, 3.4),
            (0.320, 0.132, 0.054, 0, 0.090, 3.4),
            (0.395, 0.124, 0.048, 0, 0.080, 3.2),
            (0.432, 0.092, 0.034, 0, 0.062, 2.8),
        ],
        segments=28,
        mat_idx=0,
        groove_indices={1},
        groove_mat_idx=1,
    )
    # Recessed dorsal cooling manifold louvers
    for iz in range(4):
        add_box(bm, (0, 0.138, 0.285 + iz * 0.024), (0.092, 0.012, 0.010), rot_euler=(-0.22, 0, 0), mat_idx=1)
    add_box(bm, (0, 0.128, 0.215), (0.135, 0.020, 0.052), mat_idx=2)
    finalize_mesh(
        "part_chest_armor_back",
        bm,
        [mats["titanium_white"], mats["slate_armor"], mats["pearl_trim"]],
        parent,
        "Body Panels",
        (0, 0.26, 0.06),
        0.004,
    )

    # 7. Segmented Abdominal Skirt & Neck Collar Trim (Mat 0: slate_armor, Mat 1: pearl_trim)
    bm = bmesh.new()
    # Neck collar bezel
    add_lofted_shell(
        bm,
        [
            (0.436, 0.082, 0.074, 0, 0.0, 2.6),
            (0.456, 0.072, 0.066, 0, 0.0, 2.4),
            (0.474, 0.058, 0.056, 0, 0.0, 2.2),
        ],
        segments=24,
        mat_idx=0,
    )
    # Segmented oblique abdominal armor wraps bridging waist & chest smoothly
    for iz in range(3):
        z = 0.058 + iz * 0.036
        w_scale = 1.0 + iz * 0.04
        add_lofted_shell(
            bm,
            [
                (z - 0.014, 0.095 * w_scale, 0.064 * w_scale, 0, 0.0, 3.0),
                (z + 0.014, 0.100 * w_scale, 0.068 * w_scale, 0, 0.0, 3.0),
            ],
            segments=24,
            mat_idx=0 if iz != 1 else 1,
        )
    finalize_mesh(
        "part_chest_collar_trim",
        bm,
        [mats["slate_armor"], mats["pearl_trim"]],
        parent,
        "Body Panels",
        (0, -0.06, 0.14),
        0.0025,
    )

    # 8. Subtle Green Chest Telemetry Strip (flush recessed sternum indicator)
    bm = bmesh.new()
    add_box(bm, (0, -0.140, 0.352), (0.050, 0.008, 0.007), mat_idx=0)
    add_box(bm, (0, -0.138, 0.332), (0.008, 0.008, 0.022), mat_idx=0)
    finalize_mesh("part_chest_status_strip", bm, [mats["status_led"]], parent, "Sensors", (0, -0.30, 0.06))

    # 9. Torso Socket Fasteners
    bm = bmesh.new()
    add_bolt_points(
        bm,
        [
            (-0.108, -0.128, 0.390),
            (0.108, -0.128, 0.390),
            (-0.088, -0.128, 0.268),
            (0.088, -0.128, 0.268),
            (-0.085, 0.132, 0.382),
            (0.085, 0.132, 0.382),
            (-0.085, 0.130, 0.245),
            (0.085, 0.130, 0.245),
        ],
        bolt_radius=0.0044,
    )
    finalize_mesh("part_chest_fasteners", bm, [mats["fastener_chrome"]], parent, "Mechanical Joints", (0, -0.32, 0.08))


def build_head(parent: bpy.types.Object, mats: dict[str, bpy.types.Material]) -> None:
    # Neck pivot at Z = 1.475; crown target Z = 1.750 => Z_rel top = 0.275
    # 1. Dual-Axis Neck Gimbal, Ribbed Collar Shroud & Twin Tendon Struts
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.012, 0.056, 0.050, 0, 0.004, 2.4),
            (0.022, 0.050, 0.045, 0, 0.004, 2.4),
            (0.056, 0.048, 0.044, 0, 0.004, 2.4),
            (0.082, 0.044, 0.042, 0, 0.002, 2.4),
        ],
        segments=24,
        mat_idx=0,
    )
    add_cylinder(bm, (0, 0.004, 0.058), 0.026, 0.026, 0.076, 18, (0, math.pi * 0.5, 0), mat_idx=1)
    for sx in (-1.0, 1.0):
        add_cylinder(bm, (sx * 0.036, 0.024, 0.035), 0.0095, 0.0095, 0.080, 12, (0.10, 0, 0), mat_idx=1)
    finalize_mesh("part_neck_actuator_stack", bm, [mats["graphite_joint"], mats["internal_alloy"]], parent, "Actuators", (0, 0, -0.07), 0.0018)

    # 2. Internal Cranial Sensor Frame
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (0.075, 0.048, 0.056, 0, 0.004, 2.8),
            (0.155, 0.064, 0.072, 0, 0.002, 2.8),
            (0.220, 0.058, 0.064, 0, 0.010, 2.4),
        ],
        segments=20,
        mat_idx=0,
    )
    finalize_mesh("part_head_cranium_chassis", bm, [mats["internal_alloy"]], parent, "Structural Frame", (0, 0, 0.05), 0.002)

    # 3. Sculpted Aerospace Helmet Dome & Jaw (Mat 0: titanium_white, Mat 1: slate_armor, Mat 2: pearl_trim)
    bm = bmesh.new()
    # Sleek lofted cranium recessed cleanly behind visor band Z=0.116..0.188 so shell never slices visor
    add_lofted_shell(
        bm,
        [
            (0.060, 0.046, 0.052, 0, -0.006, 2.8),
            (0.098, 0.064, 0.074, 0, 0.004, 2.6),
            (0.154, 0.068, 0.082, 0, 0.014, 2.5),
            (0.204, 0.078, 0.096, 0, 0.006, 2.4),
            (0.250, 0.060, 0.082, 0, 0.012, 2.2),
            (0.275, 0.026, 0.036, 0, 0.016, 2.0),
        ],
        segments=32,
        mat_idx=0,
        groove_indices={4},
        groove_mat_idx=1,
        front_pinch=0.88,
    )
    # Contoured lower chin / jaw assembly seated below visor (top Z=0.115 < visor Z=0.118)
    add_lofted_shell(
        bm,
        [
            (0.082, 0.048, 0.050, 0, -0.026, 2.6),
            (0.100, 0.058, 0.054, 0, -0.032, 2.5),
            (0.114, 0.052, 0.048, 0, -0.030, 2.5),
        ],
        segments=24,
        mat_idx=2,
        front_pinch=0.88,
    )
    finalize_mesh(
        "part_head_shell_upper",
        bm,
        [mats["titanium_white"], mats["slate_armor"], mats["pearl_trim"]],
        parent,
        "Body Panels",
        (0, 0.08, 0.14),
        0.003,
    )

    # 4. Bilateral Ear / Audio-LiDAR Sensor Pods
    bm = bmesh.new()
    for sx in (-1.0, 1.0):
        add_cylinder(bm, (sx * 0.078, 0.004, 0.158), 0.030, 0.026, 0.022, 24, (0, math.pi * 0.5, 0), mat_idx=0)
        add_cylinder(bm, (sx * 0.088, 0.004, 0.158), 0.018, 0.018, 0.008, 20, (0, math.pi * 0.5, 0), mat_idx=1)
        add_bolt_ring(bm, (sx * 0.091, 0.004, 0.158), 0.012, 4, 0.0022, 0.005, axis="X", mat_idx=2)
    finalize_mesh(
        "part_head_cheek_guards",
        bm,
        [mats["slate_armor"], mats["internal_alloy"], mats["fastener_chrome"]],
        parent,
        "Body Panels",
        (0, 0.04, 0.08),
        0.0015,
    )

    # 5. Seamless Flush Smoked-Glass Optical Visor (clean curve framing forehead & chin)
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (0.116, 0.070, 0.046, 0, -0.038, 2.4),
            (0.152, 0.078, 0.050, 0, -0.040, 2.3),
            (0.188, 0.076, 0.048, 0, -0.038, 2.3),
        ],
        segments=32,
        mat_idx=0,
        front_pinch=0.92,
    )
    finalize_mesh("part_head_visor", bm, [mats["visor_glass"]], parent, "Sensors", (0, -0.18, 0.02), 0.002)

    # 6. Stereo RGB + Depth Sensor Bar recessed behind visor surface
    bm = bmesh.new()
    add_box(bm, (0, -0.068, 0.156), (0.088, 0.014, 0.022), mat_idx=0)
    for sx in (-1.0, 1.0):
        add_cylinder(bm, (sx * 0.026, -0.075, 0.156), 0.010, 0.010, 0.008, 20, (math.pi * 0.5, 0, 0), mat_idx=2)
        add_cylinder(bm, (sx * 0.026, -0.078, 0.156), 0.008, 0.008, 0.006, 18, (math.pi * 0.5, 0, 0), mat_idx=1)
    add_cylinder(bm, (0, -0.076, 0.162), 0.006, 0.006, 0.006, 16, (math.pi * 0.5, 0, 0), mat_idx=1)
    finalize_mesh(
        "part_head_camera_array",
        bm,
        [mats["graphite_joint"], mats["camera_lens"], mats["internal_alloy"]],
        parent,
        "Sensors",
        (0, -0.12, 0.02),
    )

    # 7. Subtle Temple Status LEDs seated cleanly behind ear rim
    bm = bmesh.new()
    for sx in (-1.0, 1.0):
        add_box(bm, (sx * 0.078, -0.018, 0.170), (0.005, 0.020, 0.004))
    finalize_mesh("part_head_temple_leds", bm, [mats["status_led"]], parent, "Sensors", (0, -0.05, 0.08))


def build_arm(
    side: str,
    shoulder_link: bpy.types.Object,
    elbow_link: bpy.types.Object,
    hand_link: bpy.types.Object,
    fingers_pivot: bpy.types.Object,
    thumb_pivot: bpy.types.Object,
    mats: dict[str, bpy.types.Material],
) -> None:
    sx = 1.0 if side == "l" else -1.0

    # --- UPPER ARM (shoulder at 0 down to elbow -0.295) ---
    # 1. Harmonic Shoulder Actuator Drum (Mat 0: graphite_joint, Mat 1: internal_alloy, Mat 2: copper_coil, Mat 3: fastener_chrome)
    bm = bmesh.new()
    add_harmonic_drum(bm, (0, 0, 0), radius=0.044, width=0.068, axis="X", housing_mat=0, ring_mat=1, coil_mat=2, bolt_mat=3, bolt_count=8)
    add_cylinder(bm, (0, 0, -0.032), 0.034, 0.030, 0.050, 22, mat_idx=1)
    finalize_mesh(
        f"part_{side}_shoulder_actuator",
        bm,
        [mats["graphite_joint"], mats["internal_alloy"], mats["copper_coil"], mats["fastener_chrome"]],
        shoulder_link,
        "Actuators",
        (sx * 0.14, 0, 0.05),
        0.0015,
    )

    # 2. Contoured Deltoid Pauldron Cap (Mat 0: titanium_white, Mat 1: slate_armor, Mat 2: pearl_trim)
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.048, 0.038, 0.048, sx * 0.026, 0.0, 3.0),
            (-0.005, 0.044, 0.054, sx * 0.032, 0.0, 3.0),
            (0.036, 0.040, 0.048, sx * 0.024, 0.0, 2.8),
            (0.062, 0.028, 0.036, sx * 0.008, 0.0, 2.4),
        ],
        segments=24,
        mat_idx=0,
        groove_indices={1},
        groove_mat_idx=1,
    )
    add_box(bm, (sx * 0.054, 0, 0.006), (0.012, 0.054, 0.046), rot_euler=(0, sx * 0.15, 0), mat_idx=2)
    finalize_mesh(
        f"part_{side}_shoulder_pauldron",
        bm,
        [mats["titanium_white"], mats["slate_armor"], mats["pearl_trim"]],
        shoulder_link,
        "Body Panels",
        (sx * 0.24, 0, 0.06),
        0.003,
    )

    # 3. Humerus Machined Truss Frame (Mat 0: internal_alloy, Mat 1: graphite_joint)
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.275, 0.024, 0.026, 0, 0, 2.6),
            (-0.155, 0.028, 0.030, 0, 0, 2.8),
            (-0.045, 0.026, 0.028, 0, 0, 2.6),
        ],
        segments=20,
        mat_idx=0,
    )
    add_cylinder(bm, (sx * -0.024, 0.018, -0.150), 0.009, 0.009, 0.21, 12, mat_idx=1)
    finalize_mesh(f"part_{side}_upper_arm_frame", bm, [mats["internal_alloy"], mats["graphite_joint"]], shoulder_link, "Structural Frame", (sx * 0.08, 0, 0), 0.0015)

    # 4. Sculpted Bicep Armor Fairing (Mat 0: titanium_white, Mat 1: slate_armor)
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.245, 0.032, 0.036, sx * 0.006, 0, 3.0),
            (-0.175, 0.038, 0.042, sx * 0.010, 0, 3.2),
            (-0.145, 0.039, 0.043, sx * 0.010, 0, 3.2),
            (-0.065, 0.036, 0.040, sx * 0.008, 0, 3.0),
        ],
        segments=24,
        mat_idx=0,
        groove_indices={1},
        groove_mat_idx=1,
    )
    finalize_mesh(f"part_{side}_upper_arm_shell", bm, [mats["titanium_white"], mats["slate_armor"]], shoulder_link, "Body Panels", (sx * 0.18, -0.04, 0), 0.003)

    # --- FOREARM (elbow at 0 down to wrist -0.265) ---
    # 5. Elbow Clevis Actuator (Mat 0: graphite_joint, Mat 1: internal_alloy, Mat 2: copper_coil, Mat 3: fastener_chrome)
    bm = bmesh.new()
    add_harmonic_drum(bm, (0, 0, 0), radius=0.034, width=0.060, axis="X", housing_mat=0, ring_mat=1, coil_mat=2, bolt_mat=3, bolt_count=6)
    finalize_mesh(
        f"part_{side}_elbow_actuator",
        bm,
        [mats["graphite_joint"], mats["internal_alloy"], mats["copper_coil"], mats["fastener_chrome"]],
        elbow_link,
        "Mechanical Joints",
        (sx * 0.14, 0.04, 0),
        0.0015,
    )

    # 6. Forearm Truss Frame
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.250, 0.018, 0.020, 0, 0, 2.4),
            (-0.135, 0.023, 0.026, 0, 0, 2.6),
            (-0.032, 0.022, 0.024, 0, 0, 2.4),
        ],
        segments=20,
        mat_idx=0,
    )
    finalize_mesh(f"part_{side}_forearm_frame", bm, [mats["internal_alloy"]], elbow_link, "Structural Frame", (sx * 0.07, 0, 0), 0.0015)

    # 7. Tapered Anatomical Forearm Armor (Mat 0: titanium_white, Mat 1: slate_armor)
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.232, 0.024, 0.028, sx * 0.002, 0, 3.0),
            (-0.165, 0.030, 0.036, sx * 0.005, 0, 3.2),
            (-0.142, 0.032, 0.038, sx * 0.006, 0, 3.2),
            (-0.046, 0.031, 0.035, sx * 0.004, 0, 3.0),
        ],
        segments=24,
        mat_idx=0,
        groove_indices={1},
        groove_mat_idx=1,
    )
    finalize_mesh(f"part_{side}_forearm_shell", bm, [mats["titanium_white"], mats["slate_armor"]], elbow_link, "Body Panels", (sx * 0.16, -0.03, 0), 0.0028)

    # --- WRIST & MECHANICAL HAND ---
    # 8. Wrist Gimbal Actuator
    bm = bmesh.new()
    add_harmonic_drum(bm, (0, 0, 0), radius=0.023, width=0.038, axis="Z", housing_mat=0, ring_mat=1, coil_mat=1, bolt_mat=2, bolt_count=6)
    finalize_mesh(
        f"part_{side}_wrist_actuator",
        bm,
        [mats["graphite_joint"], mats["internal_alloy"], mats["fastener_chrome"]],
        hand_link,
        "Actuators",
        (sx * 0.10, 0, 0.03),
        0.0012,
    )

    # 9. Sculpted Mechanical Palm & Carbon Inner Grip Pad (Mat 0: slate_armor, Mat 1: carbon_grip)
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.088, 0.012, 0.037, 0, 0, 3.2),
            (-0.048, 0.015, 0.038, 0, 0, 3.2),
            (-0.012, 0.014, 0.030, 0, 0, 2.8),
        ],
        segments=20,
        mat_idx=0,
    )
    add_box(bm, (-sx * 0.012, 0, -0.052), (0.006, 0.062, 0.056), mat_idx=1)
    finalize_mesh(f"part_{side}_palm_chassis", bm, [mats["slate_armor"], mats["carbon_grip"]], hand_link, "Structural Frame", (sx * 0.10, 0, -0.04), 0.002)

    # 10. Dorsal Hand Carapace
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.082, 0.007, 0.034, sx * 0.012, 0, 3.0),
            (-0.046, 0.009, 0.036, sx * 0.014, 0, 3.2),
            (-0.018, 0.007, 0.028, sx * 0.011, 0, 2.8),
        ],
        segments=18,
        mat_idx=0,
    )
    finalize_mesh(f"part_{side}_hand_dorsal_plate", bm, [mats["titanium_white"]], hand_link, "Body Panels", (sx * 0.16, 0, -0.02), 0.002)

    # 11. Articulated 4 Multi-Phalanx Fingers (Mat 0: internal_alloy, Mat 1: graphite_joint, Mat 2: carbon_grip)
    bm = bmesh.new()
    y_offsets = [-0.026, -0.0085, 0.009, 0.026]
    lengths = [0.072, 0.078, 0.072, 0.058]
    for fy, fl in zip(y_offsets, lengths):
        p1 = fl * 0.44
        p2 = fl * 0.30
        p3 = fl * 0.26
        add_cylinder(bm, (0, fy, 0), 0.0065, 0.0065, 0.012, 12, (math.pi * 0.5, 0, 0), mat_idx=1)
        add_lofted_shell(bm, [(-p1, 0.0055, 0.0055, 0, fy, 2.4), (0, 0.0065, 0.0065, 0, fy, 2.4)], segments=12, mat_idx=0)
        add_cylinder(bm, (0, fy, -p1), 0.0055, 0.0055, 0.011, 10, (math.pi * 0.5, 0, 0), mat_idx=1)
        add_lofted_shell(
            bm,
            [(-p1 - p2, 0.0048, 0.0050, -sx * 0.002, fy, 2.4), (-p1, 0.0055, 0.0055, 0, fy, 2.4)],
            segments=12,
            mat_idx=0,
        )
        add_cylinder(bm, (-sx * 0.002, fy, -p1 - p2), 0.0046, 0.0046, 0.009, 10, (math.pi * 0.5, 0, 0), mat_idx=1)
        add_lofted_shell(
            bm,
            [(-p1 - p2 - p3, 0.0036, 0.0040, -sx * 0.005, fy, 2.0), (-p1 - p2, 0.0046, 0.0048, -sx * 0.002, fy, 2.4)],
            segments=12,
            mat_idx=2,
        )
    finalize_mesh(
        f"part_{side}_fingers_assembly",
        bm,
        [mats["internal_alloy"], mats["graphite_joint"], mats["carbon_grip"]],
        fingers_pivot,
        "Actuators",
        (sx * 0.10, 0, -0.09),
        0.001,
    )

    # 12. Articulated Opposable Thumb
    bm = bmesh.new()
    add_cylinder(bm, (0, 0, 0), 0.0085, 0.0085, 0.014, 12, (0, math.pi * 0.5, 0), mat_idx=1)
    add_box(bm, (-sx * 0.005, -0.014, -0.015), (0.012, 0.012, 0.030), rot_euler=(0.45, sx * 0.25, 0), taper_top=(0.9, 0.9), mat_idx=0)
    add_box(bm, (-sx * 0.010, -0.025, -0.036), (0.010, 0.010, 0.024), rot_euler=(0.25, sx * 0.15, 0), taper_top=(0.8, 0.8), mat_idx=2)
    finalize_mesh(
        f"part_{side}_thumb_assembly",
        bm,
        [mats["internal_alloy"], mats["graphite_joint"], mats["carbon_grip"]],
        thumb_pivot,
        "Actuators",
        (sx * 0.10, -0.08, -0.04),
        0.0012,
    )


def build_leg(
    side: str,
    thigh_link: bpy.types.Object,
    shin_link: bpy.types.Object,
    foot_link: bpy.types.Object,
    mats: dict[str, bpy.types.Material],
) -> None:
    sx = 1.0 if side == "l" else -1.0

    # --- THIGH (hip at 0 down to knee -0.420) ---
    # 1. Hip Planetary Actuator Stack (Mat 0: graphite_joint, Mat 1: internal_alloy, Mat 2: copper_coil, Mat 3: fastener_chrome)
    bm = bmesh.new()
    add_harmonic_drum(bm, (0, 0, 0), radius=0.052, width=0.072, axis="X", housing_mat=0, ring_mat=1, coil_mat=2, bolt_mat=3, bolt_count=8)
    add_cylinder(bm, (0, 0, -0.038), 0.040, 0.034, 0.054, 22, mat_idx=1)
    finalize_mesh(
        f"part_{side}_hip_actuator",
        bm,
        [mats["graphite_joint"], mats["internal_alloy"], mats["copper_coil"], mats["fastener_chrome"]],
        thigh_link,
        "Actuators",
        (sx * 0.15, 0, 0.04),
        0.0015,
    )

    # 2. Ribbed Femur Structural Frame + Piston Damper
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.398, 0.034, 0.036, 0, 0, 2.8),
            (-0.210, 0.038, 0.042, 0, 0, 3.0),
            (-0.045, 0.036, 0.040, 0, 0, 2.8),
        ],
        segments=20,
        mat_idx=0,
    )
    add_cylinder(bm, (sx * 0.026, 0.022, -0.195), 0.013, 0.013, 0.280, 14, mat_idx=1)
    finalize_mesh(f"part_{side}_thigh_frame", bm, [mats["internal_alloy"], mats["graphite_joint"]], thigh_link, "Structural Frame", (sx * 0.06, 0, 0), 0.002)

    # 3. Sculpted Quadriceps Armor Shell (Mat 0: titanium_white, Mat 1: slate_armor)
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.355, 0.044, 0.034, sx * 0.004, -0.024, 3.0),
            (-0.245, 0.054, 0.042, sx * 0.007, -0.028, 3.2),
            (-0.205, 0.056, 0.044, sx * 0.008, -0.028, 3.2),
            (-0.068, 0.054, 0.040, sx * 0.006, -0.024, 3.0),
        ],
        segments=24,
        mat_idx=0,
        groove_indices={1},
        groove_mat_idx=1,
    )
    finalize_mesh(f"part_{side}_thigh_armor_front", bm, [mats["titanium_white"], mats["slate_armor"]], thigh_link, "Body Panels", (sx * 0.12, -0.16, 0), 0.0035)

    # 4. Rear Hamstring Slate Guard (Mat 0: slate_armor, Mat 1: pearl_trim)
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.345, 0.040, 0.028, sx * 0.002, 0.026, 3.0),
            (-0.200, 0.052, 0.038, sx * 0.004, 0.030, 3.2),
            (-0.072, 0.050, 0.034, sx * 0.003, 0.026, 3.0),
        ],
        segments=24,
        mat_idx=0,
        groove_indices={0},
        groove_mat_idx=1,
    )
    finalize_mesh(f"part_{side}_thigh_armor_back", bm, [mats["slate_armor"], mats["pearl_trim"]], thigh_link, "Body Panels", (sx * 0.12, 0.14, 0), 0.003)

    # --- SHIN (knee at 0 down to ankle -0.405) ---
    # 5. Knee Rotary Actuator & Patella Shield (Mat 0: graphite_joint, Mat 1: internal_alloy, Mat 2: slate_armor, Mat 3: fastener_chrome)
    bm = bmesh.new()
    add_harmonic_drum(bm, (0, 0, 0), radius=0.044, width=0.076, axis="X", housing_mat=0, ring_mat=1, coil_mat=1, bolt_mat=3, bolt_count=8)
    add_lofted_shell(
        bm,
        [
            (-0.034, 0.034, 0.020, 0, -0.042, 3.0),
            (0.006, 0.038, 0.024, 0, -0.048, 3.2),
            (0.042, 0.030, 0.018, 0, -0.040, 2.8),
        ],
        segments=20,
        mat_idx=2,
    )
    finalize_mesh(
        f"part_{side}_knee_actuator",
        bm,
        [mats["graphite_joint"], mats["internal_alloy"], mats["slate_armor"], mats["fastener_chrome"]],
        shin_link,
        "Mechanical Joints",
        (sx * 0.12, -0.10, 0),
        0.002,
    )

    # 6. Tibia Truss & Dual Ankle Pushrod Linkages
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.388, 0.024, 0.026, 0, 0.004, 2.6),
            (-0.200, 0.032, 0.034, 0, 0.006, 2.8),
            (-0.038, 0.030, 0.032, 0, 0.004, 2.6),
        ],
        segments=20,
        mat_idx=0,
    )
    for rx in (-0.024, 0.024):
        add_cylinder(bm, (rx, 0.030, -0.245), 0.008, 0.008, 0.250, 12, mat_idx=1)
        add_cylinder(bm, (rx, 0.030, -0.150), 0.012, 0.012, 0.080, 12, mat_idx=0)
    finalize_mesh(f"part_{side}_shin_frame", bm, [mats["internal_alloy"], mats["fastener_chrome"]], shin_link, "Structural Frame", (sx * 0.05, 0, 0), 0.0018)

    # 7. Sculpted Anterior Shin Guard (Mat 0: titanium_white, Mat 1: slate_armor)
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.348, 0.034, 0.024, sx * 0.002, -0.022, 3.0),
            (-0.235, 0.044, 0.032, sx * 0.004, -0.026, 3.2),
            (-0.185, 0.048, 0.036, sx * 0.004, -0.028, 3.2),
            (-0.058, 0.046, 0.034, sx * 0.003, -0.024, 3.0),
        ],
        segments=24,
        mat_idx=0,
        groove_indices={1},
        groove_mat_idx=1,
    )
    finalize_mesh(f"part_{side}_shin_armor_front", bm, [mats["titanium_white"], mats["slate_armor"]], shin_link, "Body Panels", (sx * 0.10, -0.15, 0), 0.003)

    # 8. Rear Calf Actuator Cowling (Mat 0: slate_armor, Mat 1: pearl_trim)
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.295, 0.036, 0.024, 0, 0.026, 3.0),
            (-0.155, 0.048, 0.034, 0, 0.032, 3.2),
            (-0.062, 0.042, 0.028, 0, 0.028, 3.0),
        ],
        segments=24,
        mat_idx=0,
        groove_indices={0},
        groove_mat_idx=1,
    )
    finalize_mesh(f"part_{side}_shin_calf_cowling", bm, [mats["slate_armor"], mats["pearl_trim"]], shin_link, "Body Panels", (sx * 0.10, 0.14, 0), 0.0028)

    # --- FOOT (ankle at 0 -> world Z = 0.075, sole bottom at -0.075 -> world Z = 0.000) ---
    # 9. Universal Ankle Gimbal Actuator
    bm = bmesh.new()
    add_harmonic_drum(bm, (0, 0, 0), radius=0.030, width=0.062, axis="X", housing_mat=0, ring_mat=1, coil_mat=1, bolt_mat=2, bolt_count=6)
    add_cylinder(bm, (0, 0, 0), 0.024, 0.024, 0.066, 20, (math.pi * 0.5, 0, 0), mat_idx=1)
    finalize_mesh(
        f"part_{side}_ankle_actuator",
        bm,
        [mats["graphite_joint"], mats["internal_alloy"], mats["fastener_chrome"]],
        foot_link,
        "Actuators",
        (sx * 0.08, 0, 0.06),
        0.0015,
    )

    # 10. Machined Foot Chassis Bridge
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.059, 0.043, 0.098, 0, -0.028, 3.2),
            (-0.030, 0.040, 0.092, 0, -0.024, 3.2),
        ],
        segments=24,
        mat_idx=0,
    )
    finalize_mesh(f"part_{side}_foot_chassis", bm, [mats["internal_alloy"]], foot_link, "Structural Frame", (sx * 0.06, 0, -0.04), 0.002)

    # 11. Sleek Instep Dorsal Foot Fairing (Mat 0: titanium_white, Mat 1: slate_armor)
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.048, 0.046, 0.090, 0, -0.038, 3.2),
            (-0.024, 0.042, 0.072, 0, -0.024, 3.0),
            (-0.006, 0.034, 0.044, 0, -0.008, 2.6),
        ],
        segments=24,
        mat_idx=0,
        groove_indices={0},
        groove_mat_idx=1,
    )
    finalize_mesh(f"part_{side}_foot_armor", bm, [mats["titanium_white"], mats["slate_armor"]], foot_link, "Body Panels", (sx * 0.08, -0.08, 0.02), 0.0025)

    # 12. Split Rubberized Sole Contact Pads (exact bottom at -0.075 -> World Z = 0.000)
    bm = bmesh.new()
    add_box(bm, (0, -0.088, -0.067), (0.092, 0.095, 0.016), taper_top=(0.94, 0.96), mat_idx=0)
    add_box(bm, (0, 0.032, -0.067), (0.086, 0.074, 0.016), taper_top=(0.94, 0.96), mat_idx=0)
    finalize_mesh(f"part_{side}_foot_sole_pads", bm, [mats["carbon_grip"]], foot_link, "Sensors", (sx * 0.05, 0, -0.10), 0.0018)


def build_robot() -> list[str]:
    mats = create_materials()

    root = make_empty("aura_mk01_root", None, (0.0, 0.0, 0.0))
    link_pelvis = make_empty("link_pelvis", root, (0.0, 0.0, 0.910))
    build_pelvis(link_pelvis, mats)

    # Waist 3-DOF
    j_waist_yaw = make_empty("j_waist_yaw", link_pelvis, (0.0, 0.0, 0.075))
    j_waist_pitch = make_empty("j_waist_pitch", j_waist_yaw, (0.0, 0.0, 0.0))
    j_waist_roll = make_empty("j_waist_roll", j_waist_pitch, (0.0, 0.0, 0.0))
    link_torso = make_empty("link_torso", j_waist_roll, (0.0, 0.0, 0.0))
    build_torso(link_torso, mats)

    # Neck 2-DOF
    j_neck_yaw = make_empty("j_neck_yaw", link_torso, (0.0, 0.0, 0.490))
    j_neck_pitch = make_empty("j_neck_pitch", j_neck_yaw, (0.0, 0.0, 0.0))
    link_head = make_empty("link_head", j_neck_pitch, (0.0, 0.0, 0.0))
    build_head(link_head, mats)

    # Arms
    for side in ("l", "r"):
        sx = 1.0 if side == "l" else -1.0
        j_sp = make_empty(f"j_{side}_shoulder_pitch", link_torso, (sx * 0.225, 0.0, 0.415))
        j_sr = make_empty(f"j_{side}_shoulder_roll", j_sp, (0.0, 0.0, 0.0))
        j_sy = make_empty(f"j_{side}_shoulder_yaw", j_sr, (0.0, 0.0, 0.0))
        link_ua = make_empty(f"link_{side}_upper_arm", j_sy, (0.0, 0.0, 0.0))

        j_ep = make_empty(f"j_{side}_elbow_pitch", link_ua, (0.0, 0.0, -0.295))
        j_fr = make_empty(f"j_{side}_forearm_roll", j_ep, (0.0, 0.0, 0.0))
        link_fa = make_empty(f"link_{side}_forearm", j_fr, (0.0, 0.0, 0.0))

        j_wp = make_empty(f"j_{side}_wrist_pitch", link_fa, (0.0, 0.0, -0.265))
        j_wr = make_empty(f"j_{side}_wrist_roll", j_wp, (0.0, 0.0, 0.0))
        link_hand = make_empty(f"link_{side}_hand", j_wr, (0.0, 0.0, 0.0))

        j_fingers = make_empty(f"j_{side}_fingers_curl", link_hand, (0.0, 0.0, -0.088))
        j_thumb = make_empty(f"j_{side}_thumb_curl", link_hand, (-sx * 0.008, -0.036, -0.036))

        build_arm(side, link_ua, link_fa, link_hand, j_fingers, j_thumb, mats)

    # Legs
    for side in ("l", "r"):
        sx = 1.0 if side == "l" else -1.0
        j_hy = make_empty(f"j_{side}_hip_yaw", link_pelvis, (sx * 0.105, 0.0, -0.010))
        j_hr = make_empty(f"j_{side}_hip_roll", j_hy, (0.0, 0.0, 0.0))
        j_hp = make_empty(f"j_{side}_hip_pitch", j_hr, (0.0, 0.0, 0.0))
        link_thigh = make_empty(f"link_{side}_thigh", j_hp, (0.0, 0.0, 0.0))

        j_kp = make_empty(f"j_{side}_knee_pitch", link_thigh, (0.0, 0.0, -0.420))
        link_shin = make_empty(f"link_{side}_shin", j_kp, (0.0, 0.0, 0.0))

        j_ap = make_empty(f"j_{side}_ankle_pitch", link_shin, (0.0, 0.0, -0.405))
        j_ar = make_empty(f"j_{side}_ankle_roll", j_ap, (0.0, 0.0, 0.0))
        link_foot = make_empty(f"link_{side}_foot", j_ar, (0.0, 0.0, 0.0))

        build_leg(side, link_thigh, link_shin, link_foot, mats)

    part_names = [obj.name for obj in bpy.data.objects if obj.type == "MESH"]
    return sorted(part_names)


def export_glb_and_manifest(part_names: list[str]) -> None:
    os.makedirs(os.path.dirname(OUT_GLB), exist_ok=True)
    bpy.ops.export_scene.gltf(
        filepath=OUT_GLB,
        export_format="GLB",
        export_yup=True,
        export_apply=True,
        export_extras=True,
        export_materials="EXPORT",
        export_draco_mesh_compression_enable=True,
        export_draco_mesh_compression_level=6,
        export_draco_position_quantization=14,
        export_draco_normal_quantization=10,
    )

    size_bytes = os.path.getsize(OUT_GLB)
    joint_nodes = sorted([obj.name for obj in bpy.data.objects if obj.name.startswith("j_")])
    manifest = {
        "assets": [
            {
                "id": "aura-mk01",
                "name": "AURA MK-01 Humanoid Robot",
                "path": "/models/aura-mk01.glb",
                "source": "Original procedural CAD mesh generated via scripts/generate_aura_mk01.py (Blender 5.3.1)",
                "author": "AURA Robotics Platform",
                "license": "MIT (Original Project Asset)",
                "attribution": "Original AURA MK-01 mechanical design; no third-party proprietary robot geometry.",
                "scale": "1 unit = 1 meter (Y-up glTF)",
                "targetHeightMeters": 1.75,
                "conceptualMassKg": 65.0,
                "compression": "Draco Mesh Compression (level 6)",
                "fileSizeBytes": size_bytes,
                "jointCount": len(joint_nodes),
                "meshPartCount": len(part_names),
                "jointNodes": joint_nodes,
                "meshParts": part_names,
            }
        ]
    }
    with open(OUT_MANIFEST, "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=2)
    print(f"Exported {OUT_GLB} ({size_bytes} bytes, {len(joint_nodes)} joints, {len(part_names)} parts)")


if __name__ == "__main__":
    clear_scene()
    parts = build_robot()
    export_glb_and_manifest(parts)
