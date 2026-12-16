r"""
Headless Blender 5.3.1 procedural CAD generator for AURA MK-02 humanoid robot.
Produces an articulated, Draco-compressed GLB at public/models/aura-mk02.glb featuring:
- Smooth curved titanium-white composite armor panels (zero primitive cube shells)
- Rounded shoulder deltoid assemblies, detailed chest/abdominal segments & pelvic girdle
- Segmented mechanical spine, exposed rotary harmonic actuators & ball-bearing races
- Swept internal braided HV power & telemetry cable harnesses with retention clamps
- Articulated 4-finger + sculpted 2-phalanx opposable thumb assemblies & contoured feet
- Obsidian optical visor with visible recessed stereo RGB + IR depth camera array
- Preserved 35 single-axis joint pivots (j_*) & 15 rigid link nodes (link_*)
- Separated simplified collision proxy meshes (col_link_*) under each link node

Run:
  "C:\Program Files\Blender Foundation\Blender 5.3\blender.exe" --background --python scripts/generate_aura_mk02.py
"""

import json
import math
import os

import bmesh
import bpy
from mathutils import Euler, Matrix, Quaternion, Vector

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.dirname(SCRIPT_DIR)
OUT_GLB = os.path.join(PROJECT_ROOT, "public", "models", "aura-mk02.glb")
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
    alpha: float = 1.0,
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
    if "Alpha" in bsdf.inputs and alpha < 1.0:
        bsdf.inputs["Alpha"].default_value = alpha
        mat.blend_method = "BLEND" if hasattr(mat, "blend_method") else "OPAQUE"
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
            "AURA_TitaniumWhite",
            (0.885, 0.902, 0.922, 1.0),
            metallic=0.14,
            roughness=0.22,
            coat_weight=0.55,
            coat_roughness=0.08,
        ),
        "pearl_trim": make_pbr_material(
            "AURA_PearlTrim",
            (0.62, 0.66, 0.71, 1.0),
            metallic=0.52,
            roughness=0.26,
            coat_weight=0.28,
        ),
        "slate_armor": make_pbr_material(
            "AURA_SlateArmor",
            (0.115, 0.132, 0.160, 1.0),
            metallic=0.42,
            roughness=0.34,
            coat_weight=0.18,
        ),
        "graphite_joint": make_pbr_material(
            "AURA_GraphiteJoint",
            (0.068, 0.080, 0.098, 1.0),
            metallic=0.82,
            roughness=0.28,
        ),
        "internal_alloy": make_pbr_material(
            "AURA_InternalAlloy",
            (0.46, 0.51, 0.57, 1.0),
            metallic=0.92,
            roughness=0.23,
        ),
        "fastener_chrome": make_pbr_material(
            "AURA_FastenerChrome",
            (0.80, 0.84, 0.88, 1.0),
            metallic=0.98,
            roughness=0.12,
        ),
        "visor_glass": make_pbr_material(
            "AURA_VisorGlass",
            (0.015, 0.022, 0.034, 0.74),
            metallic=0.25,
            roughness=0.05,
            coat_weight=1.0,
            coat_roughness=0.02,
            alpha=0.74,
        ),
        "carbon_grip": make_pbr_material(
            "AURA_CarbonGrip",
            (0.045, 0.050, 0.058, 1.0),
            metallic=0.08,
            roughness=0.68,
        ),
        "copper_coil": make_pbr_material(
            "AURA_CopperCoil",
            (0.78, 0.44, 0.16, 1.0),
            metallic=0.94,
            roughness=0.21,
        ),
        "cable_hv": make_pbr_material(
            "AURA_CableHV",
            (0.82, 0.40, 0.10, 1.0),
            metallic=0.18,
            roughness=0.42,
        ),
        "cable_data": make_pbr_material(
            "AURA_CableData",
            (0.14, 0.62, 0.74, 1.0),
            metallic=0.22,
            roughness=0.38,
        ),
        "compute_pcb": make_pbr_material(
            "AURA_ComputePCB",
            (0.045, 0.19, 0.13, 1.0),
            metallic=0.35,
            roughness=0.34,
        ),
        "status_led": make_pbr_material(
            "AURA_StatusLED",
            (0.46, 0.89, 0.30, 1.0),
            metallic=0.0,
            roughness=0.12,
            emission_color=(0.46, 0.89, 0.30, 1.0),
            emission_strength=2.3,
        ),
        "camera_lens": make_pbr_material(
            "AURA_CameraLens",
            (0.03, 0.22, 0.34, 1.0),
            metallic=0.88,
            roughness=0.05,
            coat_weight=1.0,
            coat_roughness=0.03,
        ),
        "collider_proxy": make_pbr_material(
            "AURA_ColliderProxy",
            (0.30, 0.85, 0.45, 0.25),
            metallic=0.0,
            roughness=0.8,
            alpha=0.25,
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
    edge_split_deg: float = 42.0,
    is_collider: bool = False,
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

    if bevel_width > 0.0 and not is_collider:
        mod = obj.modifiers.new(name="Bevel", type="BEVEL")
        mod.width = bevel_width
        mod.segments = bevel_segments
        mod.limit_method = "ANGLE"
        mod.angle_limit = math.radians(32.0)

    for poly in obj.data.polygons:
        poly.use_smooth = not is_collider

    if not is_collider:
        es = obj.modifiers.new(name="EdgeSplit", type="EDGE_SPLIT")
        es.split_angle = math.radians(edge_split_deg)

    obj["aura_category"] = category
    obj["aura_explode"] = list(explode_vec)
    if is_collider:
        obj["aura_is_collider"] = 1
    return obj


# ---------------------------------------------------------------------------
# Smooth Parametric CAD BMesh Builders (Zero Boxy Armor Panels)
# ---------------------------------------------------------------------------

def _superellipse_ring(
    bm: bmesh.types.BMesh,
    cx: float,
    cy: float,
    z: float,
    rx: float,
    ry: float,
    power: float = 2.2,
    segments: int = 28,
    front_pinch: float = 1.0,
    back_pinch: float = 1.0,
    rot_z: float = 0.0,
) -> list[bmesh.types.BMVert]:
    verts: list[bmesh.types.BMVert] = []
    cos_rz = math.cos(rot_z)
    sin_rz = math.sin(rot_z)
    exp = 2.0 / max(1.1, power)
    for i in range(segments):
        ang = (2.0 * math.pi * i) / segments
        ca = math.cos(ang)
        sa = math.sin(ang)
        lx = math.copysign(abs(ca) ** exp, ca) * rx
        ly = math.copysign(abs(sa) ** exp, sa) * ry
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
    segments: int = 28,
    mat_idx: int = 0,
    cap_bottom: bool = True,
    cap_top: bool = True,
    groove_indices: set[int] | None = None,
    groove_mat_idx: int = 1,
    front_pinch: float = 1.0,
    back_pinch: float = 1.0,
    transform: Matrix | None = None,
    rot_z: float = 0.0,
) -> None:
    """Lofts smooth curved aerospace armor shell across (z, rx, ry, cx, cy, superellipse_power)."""
    rings: list[list[bmesh.types.BMVert]] = []
    for st in stations:
        z, rx, ry, cx, cy, p = st
        rings.append(_superellipse_ring(bm, cx, cy, z, rx, ry, p, segments, front_pinch, back_pinch, rot_z))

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


def add_rounded_panel(
    bm: bmesh.types.BMesh,
    center: tuple[float, float, float],
    size: tuple[float, float, float],
    rot_euler: tuple[float, float, float] = (0.0, 0.0, 0.0),
    power: float = 2.6,
    taper_top: tuple[float, float] = (0.94, 0.94),
    segments: int = 24,
    mat_idx: int = 0,
) -> None:
    """Creates a curved chamfered superellipse panel — never a flat sharp box."""
    rx, ry, hz = size[0] * 0.5, size[1] * 0.5, size[2] * 0.5
    tx, ty = taper_top
    local_bm = bmesh.new()
    stations = [
        (-hz, rx * 0.86, ry * 0.86, 0.0, 0.0, max(1.8, power - 0.3)),
        (-hz * 0.55, rx, ry, 0.0, 0.0, power),
        (hz * 0.55, rx * (0.5 + 0.5 * tx), ry * (0.5 + 0.5 * ty), 0.0, 0.0, power),
        (hz, rx * tx * 0.85, ry * ty * 0.85, 0.0, 0.0, max(1.8, power - 0.3)),
    ]
    add_lofted_shell(local_bm, stations, segments=segments, mat_idx=mat_idx)
    mat = Matrix.Translation(Vector(center)) @ Euler(rot_euler, "XYZ").to_matrix().to_4x4()
    bmesh.ops.transform(local_bm, matrix=mat, verts=local_bm.verts)
    mesh_tmp = bpy.data.meshes.new("_tmp_panel")
    local_bm.to_mesh(mesh_tmp)
    local_bm.free()
    bm.from_mesh(mesh_tmp)
    bpy.data.meshes.remove(mesh_tmp)
    # Note: from_mesh re-indexes material_index; caller keeps consistent material order or uses transform on direct add_lofted_shell.
    for f in bm.faces:
        if f.material_index == 0 and mat_idx != 0:
            # Handled cleanly below when multi-mat needed — prefer direct add_lofted_shell transform!
            pass


def add_curved_plate(
    bm: bmesh.types.BMesh,
    center: tuple[float, float, float],
    size: tuple[float, float, float],
    rot_euler: tuple[float, float, float] = (0.0, 0.0, 0.0),
    power: float = 2.5,
    taper_top: tuple[float, float] = (0.92, 0.92),
    segments: int = 24,
    mat_idx: int = 0,
) -> None:
    """Directly builds a smooth curved lofted plate with exact material index."""
    rx, ry, hz = size[0] * 0.5, size[1] * 0.5, size[2] * 0.5
    tx, ty = taper_top
    mat = Matrix.Translation(Vector(center)) @ Euler(rot_euler, "XYZ").to_matrix().to_4x4()
    add_lofted_shell(
        bm,
        [
            (-hz, rx * 0.84, ry * 0.84, 0.0, 0.0, max(1.7, power - 0.4)),
            (-hz * 0.45, rx, ry, 0.0, 0.0, power),
            (hz * 0.45, rx * (0.55 + 0.45 * tx), ry * (0.55 + 0.45 * ty), 0.0, 0.0, power),
            (hz, rx * tx * 0.82, ry * ty * 0.82, 0.0, 0.0, max(1.7, power - 0.4)),
        ],
        segments=segments,
        mat_idx=mat_idx,
        transform=mat,
    )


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


def add_cable_sweep(
    bm: bmesh.types.BMesh,
    control_pts: list[tuple[float, float, float]],
    radius: float = 0.0055,
    subdivisions: int = 18,
    radial_segments: int = 10,
    mat_idx: int = 0,
    clamp_mat_idx: int | None = None,
) -> None:
    """Sweeps a smooth Catmull-Rom cable conduit using parallel transport frames."""
    pts = [Vector(p) for p in control_pts]
    if len(pts) < 2:
        return
    ext = [pts[0] + (pts[0] - pts[1])] + pts + [pts[-1] + (pts[-1] - pts[-2])]
    sampled: list[Vector] = []
    segs = len(pts) - 1
    steps_per_seg = max(3, subdivisions // segs)
    for i in range(segs):
        p0, p1, p2, p3 = ext[i], ext[i + 1], ext[i + 2], ext[i + 3]
        for s in range(steps_per_seg):
            t = s / steps_per_seg
            t2 = t * t
            t3 = t2 * t
            pt = 0.5 * (
                (2.0 * p1)
                + (-p0 + p2) * t
                + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2
                + (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t3
            )
            sampled.append(pt)
    sampled.append(pts[-1])

    rings: list[list[bmesh.types.BMVert]] = []
    prev_tan = (sampled[1] - sampled[0]).normalized()
    ref = Vector((1, 0, 0)) if abs(prev_tan.x) < 0.85 else Vector((0, 1, 0))
    normal = prev_tan.cross(ref).normalized()

    for idx, center in enumerate(sampled):
        if idx < len(sampled) - 1:
            tan = (sampled[idx + 1] - center).normalized()
        else:
            tan = (center - sampled[idx - 1]).normalized()
        rot_q = prev_tan.rotation_difference(tan)
        normal = (rot_q @ normal).normalized()
        binorm = tan.cross(normal).normalized()
        prev_tan = tan

        ring: list[bmesh.types.BMVert] = []
        for k in range(radial_segments):
            ang = (2.0 * math.pi * k) / radial_segments
            p = center + (normal * math.cos(ang) + binorm * math.sin(ang)) * radius
            ring.append(bm.verts.new(p))
        rings.append(ring)

    for r_i in range(len(rings) - 1):
        r0 = rings[r_i]
        r1 = rings[r_i + 1]
        for k in range(radial_segments):
            nk = (k + 1) % radial_segments
            f = bm.faces.new([r0[k], r0[nk], r1[nk], r1[k]])
            f.material_index = mat_idx

    f_start = bm.faces.new(list(reversed(rings[0])))
    f_start.material_index = mat_idx
    f_end = bm.faces.new(rings[-1])
    f_end.material_index = mat_idx

    if clamp_mat_idx is not None and len(sampled) >= 6:
        for clamp_idx in (len(sampled) // 4, (3 * len(sampled)) // 4):
            c = sampled[clamp_idx]
            tan = (sampled[min(len(sampled) - 1, clamp_idx + 1)] - sampled[max(0, clamp_idx - 1)]).normalized()
            q = Vector((0, 0, 1)).rotation_difference(tan)
            mat = Matrix.Translation(c) @ q.to_matrix().to_4x4()
            res = bmesh.ops.create_cone(
                bm,
                cap_ends=True,
                cap_tris=False,
                segments=12,
                radius1=radius * 1.42,
                radius2=radius * 1.42,
                depth=radius * 1.9,
                matrix=mat,
            )
            vset = set(res["verts"])
            for f in bm.faces:
                if all(v in vset for v in f.verts):
                    f.material_index = clamp_mat_idx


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
    bolt_radius: float = 0.0046,
    bolt_depth: float = 0.0065,
    rot_euler: tuple[float, float, float] = (math.pi * 0.5, 0.0, 0.0),
    mat_idx: int = 0,
) -> None:
    for pt in points:
        add_cylinder(bm, pt, bolt_radius, bolt_radius * 0.86, bolt_depth, segments=8, rot_euler=rot_euler, mat_idx=mat_idx)


def add_bearing_ring(
    bm: bmesh.types.BMesh,
    center: tuple[float, float, float],
    radius: float,
    ball_count: int = 10,
    axis: str = "X",
    race_mat: int = 1,
    ball_mat: int = 3,
    cage_mat: int = 2,
) -> None:
    """Adds a precision open ball-bearing race assembly (outer race, balls, inner race)."""
    rot = (0.0, math.pi * 0.5, 0.0) if axis == "X" else (math.pi * 0.5, 0.0, 0.0) if axis == "Y" else (0.0, 0.0, 0.0)
    add_cylinder(bm, center, radius * 0.96, radius * 0.96, radius * 0.22, 24, rot, mat_idx=race_mat)
    add_cylinder(bm, center, radius * 0.58, radius * 0.58, radius * 0.26, 20, rot, mat_idx=cage_mat)
    ball_r = radius * 0.085
    orbit_r = radius * 0.77
    for i in range(ball_count):
        ang = (2.0 * math.pi * i) / ball_count
        if axis == "X":
            pos = (center[0], center[1] + math.cos(ang) * orbit_r, center[2] + math.sin(ang) * orbit_r)
        elif axis == "Y":
            pos = (center[0] + math.cos(ang) * orbit_r, center[1], center[2] + math.sin(ang) * orbit_r)
        else:
            pos = (center[0] + math.cos(ang) * orbit_r, center[1] + math.sin(ang) * orbit_r, center[2])
        add_sphere(bm, pos, ball_r, segments=10, rings=8, mat_idx=ball_mat)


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
    with_bearings: bool = True,
) -> None:
    """Detailed harmonic drive actuator drum with copper stator band, ball bearings & bolts."""
    rot = (0.0, math.pi * 0.5, 0.0) if axis == "X" else (math.pi * 0.5, 0.0, 0.0) if axis == "Y" else (0.0, 0.0, 0.0)
    add_cylinder(bm, center, radius, radius, width * 0.90, 28, rot, mat_idx=housing_mat)
    add_cylinder(bm, center, radius * 1.03, radius * 1.03, width * 0.20, 28, rot, mat_idx=coil_mat)

    for side_sign in (-1.0, 1.0):
        offset = side_sign * (width * 0.46)
        c_end = (
            center[0] + (offset if axis == "X" else 0.0),
            center[1] + (offset if axis == "Y" else 0.0),
            center[2] + (offset if axis == "Z" else 0.0),
        )
        add_cylinder(bm, c_end, radius * 0.88, radius * 0.80, width * 0.14, 24, rot, mat_idx=ring_mat)
        if with_bearings:
            c_bear = (
                center[0] + (side_sign * width * 0.52 if axis == "X" else 0.0),
                center[1] + (side_sign * width * 0.52 if axis == "Y" else 0.0),
                center[2] + (side_sign * width * 0.52 if axis == "Z" else 0.0),
            )
            add_bearing_ring(bm, c_bear, radius * 0.84, ball_count=10, axis=axis, race_mat=ring_mat, ball_mat=bolt_mat, cage_mat=coil_mat)
        c_cap = (
            center[0] + (side_sign * width * 0.56 if axis == "X" else 0.0),
            center[1] + (side_sign * width * 0.56 if axis == "Y" else 0.0),
            center[2] + (side_sign * width * 0.56 if axis == "Z" else 0.0),
        )
        add_cylinder(bm, c_cap, radius * 0.36, radius * 0.34, width * 0.09, 18, rot, mat_idx=housing_mat)
        add_bolt_ring(bm, c_end, radius * 0.65, bolt_count, radius * 0.072, width * 0.12, axis=axis, mat_idx=bolt_mat)


# ---------------------------------------------------------------------------
# Sub-Assembly Builders (AURA MK-02 Curved Sculpted Anatomy + Wiring + Colliders)
# ---------------------------------------------------------------------------

def add_collider_box(
    name: str,
    center: tuple[float, float, float],
    size: tuple[float, float, float],
    parent: bpy.types.Object,
    mat: bpy.types.Material,
) -> None:
    bm = bmesh.new()
    m = Matrix.Translation(Vector(center)) @ Matrix.Diagonal((size[0], size[1], size[2], 1.0))
    bmesh.ops.create_cube(bm, size=1.0, matrix=m)
    finalize_mesh(name, bm, [mat], parent, "Collision Proxy", (0, 0, 0), is_collider=True)


def build_pelvis(parent: bpy.types.Object, mats: dict[str, bpy.types.Material]) -> None:
    # 1. Pelvic Chassis & Dual Hip Bearing Yokes (Mat 0: internal_alloy, Mat 1: graphite_joint, Mat 2: fastener_chrome)
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.048, 0.080, 0.050, 0, 0.0, 2.4),
            (-0.015, 0.112, 0.062, 0, 0.0, 2.5),
            (0.032, 0.106, 0.058, 0, 0.0, 2.5),
            (0.065, 0.064, 0.048, 0, 0.0, 2.1),
        ],
        segments=28,
        mat_idx=0,
    )
    for sx in (-1.0, 1.0):
        add_cylinder(bm, (sx * 0.094, 0, -0.010), 0.044, 0.044, 0.056, 26, (0, math.pi * 0.5, 0), mat_idx=1)
        add_bolt_ring(bm, (sx * 0.122, 0, -0.010), 0.028, 8, 0.0034, 0.008, axis="X", mat_idx=2)
    finalize_mesh("part_pelvis_chassis", bm, [mats["internal_alloy"], mats["graphite_joint"], mats["fastener_chrome"]], parent, "Structural Frame", (0, 0, -0.05), 0.0022)

    # 2. Smooth Curved Pelvic Armor & Bilateral Iliac Crest Cowlings (Zero Boxes!)
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.068, 0.032, 0.022, 0, -0.050, 2.2),
            (-0.028, 0.066, 0.028, 0, -0.058, 2.3),
            (0.018, 0.102, 0.030, 0, -0.056, 2.4),
            (0.056, 0.106, 0.026, 0, -0.050, 2.3),
        ],
        segments=28,
        mat_idx=0,
        groove_indices={1},
        groove_mat_idx=1,
        front_pinch=0.92,
    )
    for sx in (-1.0, 1.0):
        add_curved_plate(
            bm,
            (sx * 0.092, -0.024, 0.036),
            (0.052, 0.074, 0.042),
            rot_euler=(-0.14, sx * -0.26, sx * 0.12),
            power=2.2,
            taper_top=(0.82, 0.84),
            segments=20,
            mat_idx=2,
        )
    finalize_mesh("part_pelvis_front_plate", bm, [mats["titanium_white"], mats["slate_armor"], mats["pearl_trim"]], parent, "Body Panels", (0, -0.15, 0), 0.003)

    # 3. Sculpted Rear Pelvic Shield
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.052, 0.060, 0.022, 0, 0.054, 2.3),
            (0.005, 0.106, 0.028, 0, 0.060, 2.4),
            (0.055, 0.102, 0.024, 0, 0.052, 2.3),
        ],
        segments=28,
        mat_idx=0,
        groove_indices={0},
        groove_mat_idx=1,
    )
    finalize_mesh("part_pelvis_rear_plate", bm, [mats["titanium_white"], mats["slate_armor"]], parent, "Body Panels", (0, 0.15, 0), 0.003)

    # 4. Pelvis Socket Fasteners
    bm = bmesh.new()
    add_bolt_points(
        bm,
        [
            (-0.070, -0.078, 0.036),
            (0.070, -0.078, 0.036),
            (-0.046, -0.082, -0.012),
            (0.046, -0.082, -0.012),
            (-0.070, 0.080, 0.028),
            (0.070, 0.080, 0.028),
        ],
        bolt_radius=0.0044,
    )
    finalize_mesh("part_pelvis_fasteners", bm, [mats["fastener_chrome"]], parent, "Mechanical Joints", (0, -0.22, 0))
    add_collider_box("col_link_pelvis", (0, 0, 0.0), (0.22, 0.136, 0.11), parent, mats["collider_proxy"])


def build_torso(parent: bpy.types.Object, mats: dict[str, bpy.types.Material]) -> None:
    # 1. Segmented Articulated Spine + Quad Linear Actuators
    bm = bmesh.new()
    for i in range(6):
        z = 0.010 + i * 0.028
        r_ring = 0.058 - i * 0.002
        add_lofted_shell(
            bm,
            [
                (z - 0.011, r_ring * 1.18, r_ring * 0.90, 0, 0.006, 2.2),
                (z, r_ring * 1.24, r_ring * 0.96, 0, 0.006, 2.2),
                (z + 0.011, r_ring * 1.18, r_ring * 0.90, 0, 0.006, 2.2),
            ],
            segments=24,
            mat_idx=0 if i % 2 == 0 else 1,
        )
    for sx in (-1.0, 1.0):
        for sy, tilt in ((-0.042, 0.14), (0.046, -0.12)):
            add_cylinder(bm, (sx * 0.072, sy, 0.075), 0.014, 0.014, 0.155, 16, (tilt, sx * -0.14, 0), mat_idx=1)
            add_cylinder(bm, (sx * 0.072, sy, 0.055), 0.019, 0.019, 0.072, 16, (tilt, sx * -0.14, 0), mat_idx=0)
            add_sphere(bm, (sx * 0.060, sy, 0.005), 0.014, segments=12, rings=8, mat_idx=2)
    finalize_mesh("part_spine_column", bm, [mats["graphite_joint"], mats["internal_alloy"], mats["fastener_chrome"]], parent, "Actuators", (0, 0.10, -0.04), 0.0016)

    # 2. Internal Ribcage & Clavicular Bridge with Rotary Bearings
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (0.145, 0.102, 0.068, 0, 0.0, 2.3),
            (0.245, 0.132, 0.082, 0, 0.0, 2.4),
            (0.355, 0.154, 0.088, 0, 0.0, 2.4),
            (0.435, 0.138, 0.072, 0, 0.0, 2.2),
        ],
        segments=28,
        mat_idx=0,
        groove_indices={1},
        groove_mat_idx=1,
    )
    add_lofted_shell(
        bm,
        [
            (0.382, 0.165, 0.052, 0, 0.0, 2.3),
            (0.415, 0.212, 0.048, 0, 0.0, 2.3),
            (0.445, 0.145, 0.042, 0, 0.0, 2.2),
        ],
        segments=28,
        mat_idx=0,
    )
    for sx in (-1.0, 1.0):
        add_harmonic_drum(
            bm, (sx * 0.186, 0.0, 0.415), radius=0.045, width=0.054, axis="X", housing_mat=1, ring_mat=0, coil_mat=2, bolt_mat=0, bolt_count=8
        )
    finalize_mesh("part_torso_chassis", bm, [mats["internal_alloy"], mats["graphite_joint"], mats["copper_coil"]], parent, "Structural Frame", (0, 0, 0.03), 0.0022)

    # 3. Torso Internal Braided Power & Sensor Wiring Harness (New Dedicated Part)
    bm = bmesh.new()
    for sx in (-1.0, 1.0):
        add_cable_sweep(
            bm,
            [
                (sx * 0.042, 0.048, 0.015),
                (sx * 0.068, 0.062, 0.120),
                (sx * 0.095, 0.052, 0.240),
                (sx * 0.135, 0.025, 0.365),
                (sx * 0.195, 0.006, 0.415),
            ],
            radius=0.0075,
            subdivisions=20,
            mat_idx=0,
            clamp_mat_idx=3,
        )
        add_cable_sweep(
            bm,
            [
                (sx * 0.024, -0.046, 0.025),
                (sx * 0.046, -0.056, 0.140),
                (sx * 0.062, -0.048, 0.280),
                (sx * 0.028, -0.018, 0.435),
                (sx * 0.018, 0.002, 0.490),
            ],
            radius=0.0052,
            subdivisions=20,
            mat_idx=1 if sx > 0 else 2,
        )
    finalize_mesh(
        "part_torso_wiring_harness",
        bm,
        [mats["carbon_grip"], mats["cable_hv"], mats["cable_data"], mats["fastener_chrome"]],
        parent,
        "Power System",
        (0, 0.12, 0.08),
    )

    # 4. Contoured 48V Battery Pack Enclosure
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (0.115, 0.086, 0.048, 0, 0.024, 2.5),
            (0.195, 0.096, 0.054, 0, 0.026, 2.5),
            (0.275, 0.088, 0.048, 0, 0.024, 2.5),
        ],
        segments=24,
        mat_idx=0,
    )
    for rz in (-0.040, 0.0, 0.040):
        add_curved_plate(bm, (0, 0.080, 0.195 + rz), (0.122, 0.010, 0.014), segments=16, mat_idx=1)
    for sx in (-1.0, 1.0):
        add_cylinder(bm, (sx * 0.072, 0.055, 0.235), 0.011, 0.011, 0.052, 16, (math.pi * 0.5, 0, 0), mat_idx=2)
    finalize_mesh("part_battery_enclosure", bm, [mats["slate_armor"], mats["copper_coil"], mats["internal_alloy"]], parent, "Power System", (0, 0.20, -0.04), 0.002)

    # 5. Central AI & Compute Module (Curved Heatsink Housing, Zero Cubes)
    bm = bmesh.new()
    add_curved_plate(bm, (0, -0.030, 0.305), (0.146, 0.064, 0.118), power=2.6, mat_idx=0)
    for ix in range(-4, 5):
        add_curved_plate(bm, (ix * 0.013, -0.064, 0.305), (0.006, 0.014, 0.094), power=2.2, segments=12, mat_idx=1)
    add_curved_plate(bm, (0, -0.062, 0.305), (0.092, 0.009, 0.036), power=2.4, segments=16, mat_idx=2)
    finalize_mesh("part_compute_core", bm, [mats["compute_pcb"], mats["internal_alloy"], mats["copper_coil"]], parent, "Computing Module", (0, -0.16, 0.04), 0.0015)

    # 6. Compound-Curved Titanium-White Pectoral Armor Carapace
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (0.152, 0.096, 0.040, 0, -0.064, 2.2),
            (0.215, 0.118, 0.054, 0, -0.074, 2.3),
            (0.255, 0.120, 0.050, 0, -0.078, 2.3),
            (0.305, 0.152, 0.064, 0, -0.084, 2.4),
            (0.375, 0.162, 0.064, 0, -0.080, 2.4),
            (0.418, 0.146, 0.054, 0, -0.070, 2.2),
            (0.446, 0.102, 0.038, 0, -0.052, 2.0),
        ],
        segments=36,
        mat_idx=0,
        groove_indices={2},
        groove_mat_idx=1,
        front_pinch=0.90,
    )
    # Sculpted curved clavicle cowls flowing organically toward rounded shoulders
    for sx in (-1.0, 1.0):
        add_curved_plate(
            bm,
            (sx * 0.138, -0.030, 0.432),
            (0.116, 0.114, 0.030),
            rot_euler=(-0.12, sx * -0.24, sx * 0.10),
            power=2.2,
            taper_top=(0.78, 0.80),
            segments=24,
            mat_idx=2,
        )
        for iz in range(3):
            add_curved_plate(
                bm,
                (sx * 0.130, -0.074, 0.305 + iz * 0.022),
                (0.034, 0.020, 0.008),
                rot_euler=(0.18, sx * -0.32, 0),
                segments=12,
                mat_idx=1,
            )
    finalize_mesh("part_chest_armor_front", bm, [mats["titanium_white"], mats["slate_armor"], mats["pearl_trim"]], parent, "Body Panels", (0, -0.26, 0.06), 0.003)

    # 7. Aerodynamic Dorsal Thoracic Armor
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (0.158, 0.094, 0.036, 0, 0.074, 2.2),
            (0.235, 0.122, 0.050, 0, 0.088, 2.4),
            (0.320, 0.136, 0.056, 0, 0.094, 2.4),
            (0.398, 0.126, 0.048, 0, 0.082, 2.2),
            (0.436, 0.090, 0.034, 0, 0.062, 2.0),
        ],
        segments=36,
        mat_idx=0,
        groove_indices={1},
        groove_mat_idx=1,
    )
    for iz in range(4):
        add_curved_plate(bm, (0, 0.142, 0.285 + iz * 0.024), (0.094, 0.012, 0.010), rot_euler=(-0.22, 0, 0), segments=14, mat_idx=1)
    add_curved_plate(bm, (0, 0.130, 0.215), (0.136, 0.022, 0.052), segments=20, mat_idx=2)
    finalize_mesh("part_chest_armor_back", bm, [mats["titanium_white"], mats["slate_armor"], mats["pearl_trim"]], parent, "Body Panels", (0, 0.26, 0.06), 0.003)

    # 8. Contoured Segmented Abdomen & Neck Collar Bezel
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (0.436, 0.082, 0.074, 0, 0.0, 2.1),
            (0.456, 0.072, 0.066, 0, 0.0, 2.0),
            (0.476, 0.058, 0.056, 0, 0.0, 2.0),
        ],
        segments=28,
        mat_idx=0,
    )
    for iz in range(4):
        z = 0.038 + iz * 0.031
        w_scale = 0.96 + iz * 0.045
        add_lofted_shell(
            bm,
            [
                (z - 0.012, 0.094 * w_scale, 0.064 * w_scale, 0, 0.0, 2.3),
                (z, 0.102 * w_scale, 0.070 * w_scale, 0, 0.0, 2.3),
                (z + 0.012, 0.096 * w_scale, 0.066 * w_scale, 0, 0.0, 2.3),
            ],
            segments=28,
            mat_idx=0 if iz != 2 else 1,
        )
    finalize_mesh("part_chest_collar_trim", bm, [mats["slate_armor"], mats["pearl_trim"]], parent, "Body Panels", (0, -0.06, 0.14), 0.0022)

    # 9. Flush Chest Telemetry Bar
    bm = bmesh.new()
    add_curved_plate(bm, (0, -0.144, 0.354), (0.048, 0.008, 0.006), segments=14, mat_idx=0)
    add_curved_plate(bm, (0, -0.142, 0.334), (0.007, 0.008, 0.020), segments=12, mat_idx=0)
    finalize_mesh("part_chest_status_strip", bm, [mats["status_led"]], parent, "Sensors", (0, -0.30, 0.06))

    # 10. Torso Retention Bolts
    bm = bmesh.new()
    add_bolt_points(
        bm,
        [
            (-0.110, -0.130, 0.390),
            (0.110, -0.130, 0.390),
            (-0.088, -0.130, 0.268),
            (0.088, -0.130, 0.268),
            (-0.085, 0.134, 0.382),
            (0.085, 0.134, 0.382),
            (-0.085, 0.132, 0.245),
            (0.085, 0.132, 0.245),
        ],
        bolt_radius=0.0044,
    )
    finalize_mesh("part_chest_fasteners", bm, [mats["fastener_chrome"]], parent, "Mechanical Joints", (0, -0.32, 0.08))
    add_collider_box("col_link_torso", (0, 0, 0.25), (0.29, 0.18, 0.42), parent, mats["collider_proxy"])


def build_head(parent: bpy.types.Object, mats: dict[str, bpy.types.Material]) -> None:
    # 1. Neck Gimbal, Actuator Struts & Braided Signal Conduit
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.012, 0.056, 0.050, 0, 0.004, 2.1),
            (0.022, 0.050, 0.045, 0, 0.004, 2.1),
            (0.056, 0.048, 0.044, 0, 0.004, 2.1),
            (0.084, 0.044, 0.042, 0, 0.002, 2.1),
        ],
        segments=28,
        mat_idx=0,
    )
    add_cylinder(bm, (0, 0.004, 0.058), 0.026, 0.026, 0.078, 20, (0, math.pi * 0.5, 0), mat_idx=1)
    for sx in (-1.0, 1.0):
        add_cylinder(bm, (sx * 0.036, 0.024, 0.035), 0.0095, 0.0095, 0.080, 14, (0.10, 0, 0), mat_idx=1)
        add_cable_sweep(
            bm,
            [(sx * 0.028, -0.026, -0.005), (sx * 0.038, -0.022, 0.045), (sx * 0.026, -0.015, 0.095)],
            radius=0.0042,
            subdivisions=10,
            mat_idx=0,
        )
    finalize_mesh("part_neck_actuator_stack", bm, [mats["graphite_joint"], mats["internal_alloy"]], parent, "Actuators", (0, 0, -0.07), 0.0016)

    # 2. Cranial Sensor Skeleton
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (0.075, 0.048, 0.054, 0, 0.004, 2.2),
            (0.155, 0.062, 0.070, 0, 0.004, 2.2),
            (0.220, 0.056, 0.062, 0, 0.010, 2.0),
        ],
        segments=24,
        mat_idx=0,
    )
    finalize_mesh("part_head_cranium_chassis", bm, [mats["internal_alloy"]], parent, "Structural Frame", (0, 0, 0.05), 0.0018)

    # 3. Sculpted Titanium-White Cranium & Mandible Chin Shell
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (0.062, 0.046, 0.052, 0, -0.004, 2.2),
            (0.100, 0.066, 0.076, 0, 0.006, 2.1),
            (0.154, 0.072, 0.084, 0, 0.016, 2.1),
            (0.206, 0.080, 0.098, 0, 0.006, 2.0),
            (0.252, 0.062, 0.084, 0, 0.012, 2.0),
            (0.275, 0.024, 0.034, 0, 0.016, 2.0),
        ],
        segments=36,
        mat_idx=0,
        groove_indices={4},
        groove_mat_idx=1,
        front_pinch=0.88,
    )
    add_lofted_shell(
        bm,
        [
            (0.082, 0.046, 0.052, 0, -0.026, 2.2),
            (0.100, 0.060, 0.056, 0, -0.034, 2.2),
            (0.115, 0.054, 0.050, 0, -0.032, 2.1),
        ],
        segments=28,
        mat_idx=2,
        front_pinch=0.86,
    )
    finalize_mesh("part_head_shell_upper", bm, [mats["titanium_white"], mats["slate_armor"], mats["pearl_trim"]], parent, "Body Panels", (0, 0.08, 0.14), 0.0025)

    # 4. Ear Audio-LiDAR Sensor Drums with Bearings
    bm = bmesh.new()
    for sx in (-1.0, 1.0):
        add_cylinder(bm, (sx * 0.078, 0.004, 0.158), 0.031, 0.027, 0.022, 26, (0, math.pi * 0.5, 0), mat_idx=0)
        add_bearing_ring(bm, (sx * 0.089, 0.004, 0.158), 0.020, ball_count=8, axis="X", race_mat=1, ball_mat=2, cage_mat=0)
        add_bolt_ring(bm, (sx * 0.092, 0.004, 0.158), 0.012, 4, 0.0020, 0.005, axis="X", mat_idx=2)
    finalize_mesh("part_head_cheek_guards", bm, [mats["slate_armor"], mats["internal_alloy"], mats["fastener_chrome"]], parent, "Body Panels", (0, 0.04, 0.08), 0.0014)

    # 5. Seamless Flush Smoked-Glass Optical Visor
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (0.116, 0.069, 0.045, 0, -0.039, 2.1),
            (0.152, 0.078, 0.050, 0, -0.042, 2.0),
            (0.188, 0.076, 0.048, 0, -0.039, 2.0),
        ],
        segments=36,
        mat_idx=0,
        front_pinch=0.90,
    )
    finalize_mesh("part_head_visor", bm, [mats["visor_glass"]], parent, "Sensors", (0, -0.18, 0.02), 0.0018)

    # 6. Integrated Stereo RGB + Depth Sensor Bar Behind Translucent Visor
    bm = bmesh.new()
    add_curved_plate(bm, (0, -0.066, 0.156), (0.092, 0.016, 0.024), power=2.2, segments=18, mat_idx=0)
    for sx in (-1.0, 1.0):
        add_cylinder(bm, (sx * 0.028, -0.074, 0.156), 0.011, 0.011, 0.009, 22, (math.pi * 0.5, 0, 0), mat_idx=2)
        add_cylinder(bm, (sx * 0.028, -0.077, 0.156), 0.0085, 0.0085, 0.006, 20, (math.pi * 0.5, 0, 0), mat_idx=1)
    add_cylinder(bm, (0, -0.075, 0.160), 0.007, 0.007, 0.007, 18, (math.pi * 0.5, 0, 0), mat_idx=1)
    add_cylinder(bm, (0, -0.076, 0.147), 0.004, 0.004, 0.006, 14, (math.pi * 0.5, 0, 0), mat_idx=3)
    finalize_mesh(
        "part_head_camera_array",
        bm,
        [mats["graphite_joint"], mats["camera_lens"], mats["internal_alloy"], mats["status_led"]],
        parent,
        "Sensors",
        (0, -0.12, 0.02),
    )

    # 7. Curved Temple Status Indicators
    bm = bmesh.new()
    for sx in (-1.0, 1.0):
        add_curved_plate(bm, (sx * 0.079, -0.018, 0.170), (0.005, 0.022, 0.005), segments=12, mat_idx=0)
    finalize_mesh("part_head_temple_leds", bm, [mats["status_led"]], parent, "Sensors", (0, -0.05, 0.08))
    add_collider_box("col_link_head", (0, 0, 0.14), (0.15, 0.17, 0.22), parent, mats["collider_proxy"])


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

    # 1. Harmonic Shoulder Drum with Open Ball Bearing Cage
    bm = bmesh.new()
    add_harmonic_drum(bm, (0, 0, 0), radius=0.045, width=0.068, axis="X", housing_mat=0, ring_mat=1, coil_mat=2, bolt_mat=3, bolt_count=8)
    add_cylinder(bm, (0, 0, -0.032), 0.034, 0.030, 0.052, 24, mat_idx=1)
    finalize_mesh(f"part_{side}_shoulder_actuator", bm, [mats["graphite_joint"], mats["internal_alloy"], mats["copper_coil"], mats["fastener_chrome"]], shoulder_link, "Actuators", (sx * 0.14, 0, 0.05), 0.0015)

    # 2. Rounded Sculpted Shoulder Pauldron Assembly
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.054, 0.036, 0.046, sx * 0.028, 0.0, 2.0),
            (-0.015, 0.046, 0.054, sx * 0.034, 0.0, 2.0),
            (0.022, 0.044, 0.052, sx * 0.030, 0.0, 2.0),
            (0.054, 0.032, 0.038, sx * 0.016, 0.0, 2.0),
            (0.070, 0.016, 0.020, sx * 0.004, 0.0, 2.0),
        ],
        segments=32,
        mat_idx=0,
        groove_indices={1},
        groove_mat_idx=1,
    )
    add_curved_plate(bm, (sx * 0.056, 0, 0.004), (0.014, 0.052, 0.048), rot_euler=(0, sx * 0.16, 0), power=2.2, segments=18, mat_idx=2)
    finalize_mesh(f"part_{side}_shoulder_pauldron", bm, [mats["titanium_white"], mats["slate_armor"], mats["pearl_trim"]], shoulder_link, "Body Panels", (sx * 0.24, 0, 0.06), 0.0028)

    # 3. Machined Humerus Truss Frame + Damper
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.278, 0.024, 0.026, 0, 0, 2.2),
            (-0.155, 0.028, 0.030, 0, 0, 2.2),
            (-0.042, 0.026, 0.028, 0, 0, 2.2),
        ],
        segments=22,
        mat_idx=0,
    )
    add_cylinder(bm, (sx * -0.024, 0.018, -0.150), 0.009, 0.009, 0.21, 14, mat_idx=1)
    finalize_mesh(f"part_{side}_upper_arm_frame", bm, [mats["internal_alloy"], mats["graphite_joint"]], shoulder_link, "Structural Frame", (sx * 0.08, 0, 0), 0.0014)

    # 4. Arm Internal Braided Cabling (Shoulder -> Elbow -> Forearm)
    bm = bmesh.new()
    add_cable_sweep(
        bm,
        [
            (-sx * 0.020, 0.022, -0.035),
            (-sx * 0.032, 0.028, -0.120),
            (-sx * 0.034, 0.024, -0.220),
            (-sx * 0.028, 0.020, -0.295),
        ],
        radius=0.0052,
        subdivisions=16,
        mat_idx=0,
        clamp_mat_idx=2,
    )
    add_cable_sweep(
        bm,
        [
            (-sx * 0.014, -0.022, -0.045),
            (-sx * 0.026, -0.028, -0.155),
            (-sx * 0.024, -0.020, -0.285),
        ],
        radius=0.0038,
        subdivisions=14,
        mat_idx=1,
    )
    finalize_mesh(f"part_{side}_arm_cabling", bm, [mats["carbon_grip"], mats["cable_hv"], mats["fastener_chrome"]], shoulder_link, "Power System", (sx * 0.06, 0.08, 0))

    # 5. Seamless Contoured Bicep Armor (Smooth Compound Curve, No Flat Stripe Ring)
    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.248, 0.032, 0.036, sx * 0.008, 0, 2.1),
            (-0.190, 0.039, 0.044, sx * 0.012, 0, 2.2),
            (-0.120, 0.040, 0.045, sx * 0.012, 0, 2.2),
            (-0.064, 0.035, 0.039, sx * 0.008, 0, 2.1),
        ],
        segments=32,
        mat_idx=0,
    )
    add_curved_plate(bm, (-sx * 0.022, 0, -0.155), (0.012, 0.042, 0.135), segments=16, mat_idx=1)
    finalize_mesh(f"part_{side}_upper_arm_shell", bm, [mats["titanium_white"], mats["slate_armor"]], shoulder_link, "Body Panels", (sx * 0.18, -0.04, 0), 0.0025)
    add_collider_box(f"col_link_{side}_upper_arm", (0, 0, -0.145), (0.08, 0.08, 0.27), shoulder_link, mats["collider_proxy"])

    # --- FOREARM ---
    bm = bmesh.new()
    add_harmonic_drum(bm, (0, 0, 0), radius=0.035, width=0.062, axis="X", housing_mat=0, ring_mat=1, coil_mat=2, bolt_mat=3, bolt_count=6)
    finalize_mesh(f"part_{side}_elbow_actuator", bm, [mats["graphite_joint"], mats["internal_alloy"], mats["copper_coil"], mats["fastener_chrome"]], elbow_link, "Mechanical Joints", (sx * 0.14, 0.04, 0), 0.0014)

    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.250, 0.018, 0.020, 0, 0, 2.1),
            (-0.135, 0.023, 0.026, 0, 0, 2.2),
            (-0.032, 0.022, 0.024, 0, 0, 2.1),
        ],
        segments=22,
        mat_idx=0,
    )
    add_cable_sweep(bm, [(-sx * 0.020, 0.018, -0.03), (-sx * 0.022, 0.020, -0.13), (-sx * 0.016, 0.014, -0.24)], radius=0.0038, subdivisions=12, mat_idx=1)
    finalize_mesh(f"part_{side}_forearm_frame", bm, [mats["internal_alloy"], mats["cable_data"]], elbow_link, "Structural Frame", (sx * 0.07, 0, 0), 0.0014)

    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.234, 0.024, 0.028, sx * 0.004, 0, 2.1),
            (-0.168, 0.031, 0.037, sx * 0.007, 0, 2.2),
            (-0.100, 0.033, 0.039, sx * 0.007, 0, 2.2),
            (-0.044, 0.030, 0.034, sx * 0.005, 0, 2.1),
        ],
        segments=32,
        mat_idx=0,
    )
    add_curved_plate(bm, (-sx * 0.018, 0, -0.140), (0.010, 0.034, 0.140), segments=16, mat_idx=1)
    finalize_mesh(f"part_{side}_forearm_shell", bm, [mats["titanium_white"], mats["slate_armor"]], elbow_link, "Body Panels", (sx * 0.16, -0.03, 0), 0.0024)
    add_collider_box(f"col_link_{side}_forearm", (0, 0, -0.132), (0.064, 0.064, 0.25), elbow_link, mats["collider_proxy"])

    # --- WRIST & ARTICULATED HAND ---
    bm = bmesh.new()
    add_harmonic_drum(bm, (0, 0, 0), radius=0.023, width=0.038, axis="Z", housing_mat=0, ring_mat=1, coil_mat=1, bolt_mat=2, bolt_count=6)
    finalize_mesh(f"part_{side}_wrist_actuator", bm, [mats["graphite_joint"], mats["internal_alloy"], mats["fastener_chrome"]], hand_link, "Actuators", (sx * 0.10, 0, 0.03), 0.0012)

    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.088, 0.012, 0.037, 0, 0, 2.3),
            (-0.048, 0.015, 0.039, 0, 0, 2.4),
            (-0.012, 0.014, 0.030, 0, 0, 2.2),
        ],
        segments=24,
        mat_idx=0,
    )
    add_curved_plate(bm, (-sx * 0.012, 0, -0.052), (0.007, 0.060, 0.056), power=2.2, segments=16, mat_idx=1)
    finalize_mesh(f"part_{side}_palm_chassis", bm, [mats["slate_armor"], mats["carbon_grip"]], hand_link, "Structural Frame", (sx * 0.10, 0, -0.04), 0.0018)

    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.084, 0.008, 0.035, sx * 0.012, 0, 2.2),
            (-0.048, 0.010, 0.038, sx * 0.014, 0, 2.3),
            (-0.016, 0.007, 0.029, sx * 0.011, 0, 2.1),
        ],
        segments=24,
        mat_idx=0,
    )
    finalize_mesh(f"part_{side}_hand_dorsal_plate", bm, [mats["titanium_white"]], hand_link, "Body Panels", (sx * 0.16, 0, -0.02), 0.0018)

    # 4 Articulated Multi-Phalanx Fingers (Zero Boxes!)
    bm = bmesh.new()
    y_offsets = [-0.026, -0.0085, 0.009, 0.026]
    lengths = [0.072, 0.078, 0.072, 0.058]
    for fy, fl in zip(y_offsets, lengths):
        p1, p2, p3 = fl * 0.44, fl * 0.30, fl * 0.26
        add_cylinder(bm, (0, fy, 0), 0.0065, 0.0065, 0.012, 14, (math.pi * 0.5, 0, 0), mat_idx=1)
        add_lofted_shell(bm, [(-p1, 0.0056, 0.0056, 0, fy, 2.0), (0, 0.0066, 0.0066, 0, fy, 2.0)], segments=14, mat_idx=0)
        add_cylinder(bm, (0, fy, -p1), 0.0055, 0.0055, 0.011, 12, (math.pi * 0.5, 0, 0), mat_idx=1)
        add_lofted_shell(bm, [(-p1 - p2, 0.0049, 0.0051, -sx * 0.002, fy, 2.0), (-p1, 0.0056, 0.0056, 0, fy, 2.0)], segments=14, mat_idx=0)
        add_cylinder(bm, (-sx * 0.002, fy, -p1 - p2), 0.0046, 0.0046, 0.009, 12, (math.pi * 0.5, 0, 0), mat_idx=1)
        add_lofted_shell(bm, [(-p1 - p2 - p3, 0.0036, 0.0040, -sx * 0.005, fy, 1.9), (-p1 - p2, 0.0047, 0.0049, -sx * 0.002, fy, 2.0)], segments=14, mat_idx=2)
    finalize_mesh(f"part_{side}_fingers_assembly", bm, [mats["internal_alloy"], mats["graphite_joint"], mats["carbon_grip"]], fingers_pivot, "Actuators", (sx * 0.10, 0, -0.09), 0.0009)

    # Anatomical Curved 2-Phalanx Opposable Thumb (Zero Boxes!)
    bm = bmesh.new()
    add_cylinder(bm, (0, 0, 0), 0.0085, 0.0085, 0.014, 14, (0, math.pi * 0.5, 0), mat_idx=1)
    m_th1 = Matrix.Translation(Vector((-sx * 0.005, -0.013, -0.015))) @ Euler((0.45, sx * 0.24, 0), "XYZ").to_matrix().to_4x4()
    add_lofted_shell(bm, [(-0.015, 0.0062, 0.0062, 0, 0, 2.0), (0.015, 0.0072, 0.0072, 0, 0, 2.0)], segments=14, mat_idx=0, transform=m_th1)
    add_cylinder(bm, (-sx * 0.008, -0.020, -0.028), 0.0055, 0.0055, 0.011, 12, (0, math.pi * 0.5, 0), mat_idx=1)
    m_th2 = Matrix.Translation(Vector((-sx * 0.010, -0.026, -0.037))) @ Euler((0.25, sx * 0.14, 0), "XYZ").to_matrix().to_4x4()
    add_lofted_shell(bm, [(-0.012, 0.0042, 0.0045, 0, 0, 1.9), (0.012, 0.0055, 0.0056, 0, 0, 2.0)], segments=14, mat_idx=2, transform=m_th2)
    finalize_mesh(f"part_{side}_thumb_assembly", bm, [mats["internal_alloy"], mats["graphite_joint"], mats["carbon_grip"]], thumb_pivot, "Actuators", (sx * 0.10, -0.08, -0.04), 0.001)
    add_collider_box(f"col_link_{side}_hand", (0, 0, -0.075), (0.04, 0.08, 0.15), hand_link, mats["collider_proxy"])


def build_leg(
    side: str,
    thigh_link: bpy.types.Object,
    shin_link: bpy.types.Object,
    foot_link: bpy.types.Object,
    mats: dict[str, bpy.types.Material],
) -> None:
    sx = 1.0 if side == "l" else -1.0

    # --- THIGH ---
    bm = bmesh.new()
    add_harmonic_drum(bm, (0, 0, 0), radius=0.053, width=0.072, axis="X", housing_mat=0, ring_mat=1, coil_mat=2, bolt_mat=3, bolt_count=8)
    add_cylinder(bm, (0, 0, -0.038), 0.040, 0.034, 0.056, 24, mat_idx=1)
    finalize_mesh(f"part_{side}_hip_actuator", bm, [mats["graphite_joint"], mats["internal_alloy"], mats["copper_coil"], mats["fastener_chrome"]], thigh_link, "Actuators", (sx * 0.15, 0, 0.04), 0.0014)

    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.398, 0.034, 0.036, 0, 0, 2.2),
            (-0.210, 0.038, 0.042, 0, 0, 2.2),
            (-0.045, 0.036, 0.040, 0, 0, 2.2),
        ],
        segments=24,
        mat_idx=0,
    )
    add_cylinder(bm, (sx * 0.026, 0.022, -0.195), 0.013, 0.013, 0.280, 16, mat_idx=1)
    finalize_mesh(f"part_{side}_thigh_frame", bm, [mats["internal_alloy"], mats["graphite_joint"]], thigh_link, "Structural Frame", (sx * 0.06, 0, 0), 0.0018)

    # Leg Braided Power & Actuator Cable Loom
    bm = bmesh.new()
    add_cable_sweep(
        bm,
        [
            (sx * 0.034, 0.026, -0.040),
            (sx * 0.042, 0.032, -0.165),
            (sx * 0.040, 0.028, -0.310),
            (sx * 0.032, 0.018, -0.420),
        ],
        radius=0.0062,
        subdivisions=18,
        mat_idx=0,
        clamp_mat_idx=2,
    )
    add_cable_sweep(
        bm,
        [
            (sx * 0.022, 0.032, -0.060),
            (sx * 0.032, 0.038, -0.210),
            (sx * 0.026, 0.026, -0.395),
        ],
        radius=0.0044,
        subdivisions=16,
        mat_idx=1,
    )
    finalize_mesh(f"part_{side}_leg_cabling", bm, [mats["carbon_grip"], mats["cable_hv"], mats["fastener_chrome"]], thigh_link, "Power System", (sx * 0.08, 0.08, 0))

    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.358, 0.044, 0.034, sx * 0.004, -0.024, 2.2),
            (-0.255, 0.055, 0.044, sx * 0.007, -0.028, 2.3),
            (-0.155, 0.057, 0.045, sx * 0.008, -0.028, 2.3),
            (-0.068, 0.053, 0.040, sx * 0.006, -0.024, 2.2),
        ],
        segments=32,
        mat_idx=0,
    )
    add_curved_plate(bm, (sx * 0.048, -0.018, -0.215), (0.012, 0.038, 0.165), segments=16, mat_idx=1)
    finalize_mesh(f"part_{side}_thigh_armor_front", bm, [mats["titanium_white"], mats["slate_armor"]], thigh_link, "Body Panels", (sx * 0.12, -0.16, 0), 0.003)

    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.345, 0.040, 0.028, sx * 0.002, 0.026, 2.2),
            (-0.200, 0.052, 0.038, sx * 0.004, 0.030, 2.3),
            (-0.072, 0.050, 0.034, sx * 0.003, 0.026, 2.2),
        ],
        segments=32,
        mat_idx=0,
        groove_indices={0},
        groove_mat_idx=1,
    )
    finalize_mesh(f"part_{side}_thigh_armor_back", bm, [mats["slate_armor"], mats["pearl_trim"]], thigh_link, "Body Panels", (sx * 0.12, 0.14, 0), 0.0028)
    add_collider_box(f"col_link_{side}_thigh", (0, 0, -0.21), (0.104, 0.11, 0.39), thigh_link, mats["collider_proxy"])

    # --- SHIN ---
    bm = bmesh.new()
    add_harmonic_drum(bm, (0, 0, 0), radius=0.045, width=0.076, axis="X", housing_mat=0, ring_mat=1, coil_mat=1, bolt_mat=3, bolt_count=8)
    add_lofted_shell(
        bm,
        [
            (-0.036, 0.034, 0.020, 0, -0.042, 2.2),
            (0.006, 0.040, 0.025, 0, -0.048, 2.3),
            (0.044, 0.030, 0.018, 0, -0.040, 2.1),
        ],
        segments=24,
        mat_idx=2,
    )
    finalize_mesh(f"part_{side}_knee_actuator", bm, [mats["graphite_joint"], mats["internal_alloy"], mats["slate_armor"], mats["fastener_chrome"]], shin_link, "Mechanical Joints", (sx * 0.12, -0.10, 0), 0.0018)

    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.388, 0.024, 0.026, 0, 0.004, 2.1),
            (-0.200, 0.032, 0.034, 0, 0.006, 2.2),
            (-0.038, 0.030, 0.032, 0, 0.004, 2.1),
        ],
        segments=24,
        mat_idx=0,
    )
    for rx in (-0.024, 0.024):
        add_cylinder(bm, (rx, 0.030, -0.245), 0.008, 0.008, 0.250, 14, mat_idx=1)
        add_cylinder(bm, (rx, 0.030, -0.150), 0.012, 0.012, 0.080, 14, mat_idx=0)
    finalize_mesh(f"part_{side}_shin_frame", bm, [mats["internal_alloy"], mats["fastener_chrome"]], shin_link, "Structural Frame", (sx * 0.05, 0, 0), 0.0016)

    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.348, 0.034, 0.024, sx * 0.002, -0.022, 2.2),
            (-0.235, 0.045, 0.033, sx * 0.004, -0.026, 2.3),
            (-0.145, 0.049, 0.036, sx * 0.004, -0.028, 2.3),
            (-0.058, 0.045, 0.033, sx * 0.003, -0.024, 2.2),
        ],
        segments=32,
        mat_idx=0,
    )
    add_curved_plate(bm, (sx * 0.038, -0.012, -0.200), (0.010, 0.030, 0.145), segments=16, mat_idx=1)
    finalize_mesh(f"part_{side}_shin_armor_front", bm, [mats["titanium_white"], mats["slate_armor"]], shin_link, "Body Panels", (sx * 0.10, -0.15, 0), 0.0028)

    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.295, 0.036, 0.024, 0, 0.026, 2.2),
            (-0.155, 0.048, 0.034, 0, 0.032, 2.3),
            (-0.062, 0.042, 0.028, 0, 0.028, 2.2),
        ],
        segments=32,
        mat_idx=0,
        groove_indices={0},
        groove_mat_idx=1,
    )
    finalize_mesh(f"part_{side}_shin_calf_cowling", bm, [mats["slate_armor"], mats["pearl_trim"]], shin_link, "Body Panels", (sx * 0.10, 0.14, 0), 0.0025)
    add_collider_box(f"col_link_{side}_shin", (0, 0, -0.20), (0.09, 0.09, 0.38), shin_link, mats["collider_proxy"])

    # --- FOOT (Exact Sole Plane at Local Z = -0.075 -> World Y = 0.000) ---
    bm = bmesh.new()
    add_harmonic_drum(bm, (0, 0, 0), radius=0.031, width=0.064, axis="X", housing_mat=0, ring_mat=1, coil_mat=1, bolt_mat=2, bolt_count=6)
    add_cylinder(bm, (0, 0, 0), 0.024, 0.024, 0.068, 22, (math.pi * 0.5, 0, 0), mat_idx=1)
    finalize_mesh(f"part_{side}_ankle_actuator", bm, [mats["graphite_joint"], mats["internal_alloy"], mats["fastener_chrome"]], foot_link, "Actuators", (sx * 0.08, 0, 0.06), 0.0014)

    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.059, 0.044, 0.098, 0, -0.028, 2.4),
            (-0.030, 0.041, 0.092, 0, -0.024, 2.4),
        ],
        segments=28,
        mat_idx=0,
    )
    finalize_mesh(f"part_{side}_foot_chassis", bm, [mats["internal_alloy"]], foot_link, "Structural Frame", (sx * 0.06, 0, -0.04), 0.0018)

    bm = bmesh.new()
    add_lofted_shell(
        bm,
        [
            (-0.048, 0.047, 0.092, 0, -0.038, 2.3),
            (-0.024, 0.043, 0.074, 0, -0.024, 2.2),
            (-0.006, 0.035, 0.046, 0, -0.008, 2.0),
        ],
        segments=28,
        mat_idx=0,
        groove_indices={0},
        groove_mat_idx=1,
    )
    finalize_mesh(f"part_{side}_foot_armor", bm, [mats["titanium_white"], mats["slate_armor"]], foot_link, "Body Panels", (sx * 0.08, -0.08, 0.02), 0.0022)

    # Contoured Non-Box Heel & Forefoot Rubber Sole Contact Pads (Sole bottom strictly at Z = -0.075)
    bm = bmesh.new()
    add_curved_plate(bm, (0, -0.088, -0.067), (0.092, 0.095, 0.016), power=2.6, taper_top=(0.94, 0.96), segments=24, mat_idx=0)
    add_curved_plate(bm, (0, 0.032, -0.067), (0.086, 0.074, 0.016), power=2.4, taper_top=(0.94, 0.96), segments=24, mat_idx=0)
    finalize_mesh(f"part_{side}_foot_sole_pads", bm, [mats["carbon_grip"]], foot_link, "Sensors", (sx * 0.05, 0, -0.10), 0.0016)
    add_collider_box(f"col_link_{side}_foot", (0, -0.028, -0.0375), (0.112, 0.22, 0.075), foot_link, mats["collider_proxy"])


def build_robot() -> list[str]:
    mats = create_materials()

    root = make_empty("aura_mk02_root", None, (0.0, 0.0, 0.0))
    link_pelvis = make_empty("link_pelvis", root, (0.0, 0.0, 0.910))
    build_pelvis(link_pelvis, mats)

    j_waist_yaw = make_empty("j_waist_yaw", link_pelvis, (0.0, 0.0, 0.075))
    j_waist_pitch = make_empty("j_waist_pitch", j_waist_yaw, (0.0, 0.0, 0.0))
    j_waist_roll = make_empty("j_waist_roll", j_waist_pitch, (0.0, 0.0, 0.0))
    link_torso = make_empty("link_torso", j_waist_roll, (0.0, 0.0, 0.0))
    build_torso(link_torso, mats)

    j_neck_yaw = make_empty("j_neck_yaw", link_torso, (0.0, 0.0, 0.490))
    j_neck_pitch = make_empty("j_neck_pitch", j_neck_yaw, (0.0, 0.0, 0.0))
    link_head = make_empty("link_head", j_neck_pitch, (0.0, 0.0, 0.0))
    build_head(link_head, mats)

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

    visual_parts = sorted([obj.name for obj in bpy.data.objects if obj.type == "MESH" and obj.name.startswith("part_")])
    return visual_parts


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
    collider_nodes = sorted([obj.name for obj in bpy.data.objects if obj.name.startswith("col_link_")])
    manifest = {
        "assets": [
            {
                "id": "aura-mk02",
                "name": "AURA MK-02 Humanoid Robot",
                "path": "/models/aura-mk02.glb",
                "source": "Original procedural CAD mesh generated via scripts/generate_aura_mk02.py (Blender 5.3.1)",
                "author": "AURA Robotics Platform",
                "license": "MIT (Original Project Asset)",
                "attribution": "Original AURA MK-02 mechanical design; no third-party proprietary robot geometry.",
                "scale": "1 unit = 1 meter (Y-up glTF)",
                "targetHeightMeters": 1.75,
                "conceptualMassKg": 65.0,
                "compression": "Draco Mesh Compression (level 6)",
                "fileSizeBytes": size_bytes,
                "jointCount": len(joint_nodes),
                "meshPartCount": len(part_names),
                "collisionMeshCount": len(collider_nodes),
                "jointNodes": joint_nodes,
                "meshParts": part_names,
                "collisionNodes": collider_nodes,
            }
        ]
    }
    with open(OUT_MANIFEST, "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=2)
    print(f"Exported {OUT_GLB} ({size_bytes} bytes, {len(joint_nodes)} joints, {len(part_names)} visual parts, {len(collider_nodes)} colliders)")


if __name__ == "__main__":
    clear_scene()
    parts = build_robot()
    export_glb_and_manifest(parts)
