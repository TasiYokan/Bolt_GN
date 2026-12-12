# SPDX-License-Identifier: GPL-3.0-or-later
"""Pure-quad bolt head generators (all 6 types: Hex, Cap, Dome, Countersink, 12-Point, None).

Topology contract:
- Bearing / washer face sits at Z = 0, connecting to the shank at radius R_shank
  with `ring_verts` vertices at theta_i = 2*pi*i / ring_verts.
- Top inner opening has radius `hole_radius` at Z = head_top_z, connecting 1:1
  with the drive bit outer boundary (or QuadCap when Bit == None).
- All surfaces use (R*sin(theta), R*cos(theta), Z) traced top-inner -> outer -> bottom-inner,
  guaranteeing strictly outward normals.
"""

import math
import bpy
from .builder import NodeBuilder


def build_profile_revolve(b: NodeBuilder, ring_verts, rows_r_z):
    """Build a revolved (or polar-modulated) pure-quad mesh from (R, Z) rows.

    `rows_r_z` may be a list of (R, Z) tuples or a callable(theta) -> list[(R, Z)]
    so polar functions of theta are evaluated once and shared across rows.
    """
    vx = b.imath("ADD", ring_verts, 1)
    grid_node = b.add("GeometryNodeMeshGrid")
    b.bind(grid_node.inputs["Size X"], 1.0)
    b.bind(grid_node.inputs["Size Y"], 1.0)
    b.bind(grid_node.inputs["Vertices X"], vx)

    idx = b.index()
    row_node = b.add("FunctionNodeIntegerMath", operation="FLOORED_MODULO")
    b.bind(row_node.inputs[0], idx)
    col_node = b.add("FunctionNodeIntegerMath", operation="DIVIDE_FLOOR")
    b.bind(col_node.inputs[0], idx)

    theta = b.math("MULTIPLY", col_node.outputs[0], b.math("DIVIDE", 2.0 * math.pi, ring_verts))

    rows = rows_r_z(theta) if callable(rows_r_z) else rows_r_z
    n_rows = len(rows)
    grid_node.inputs["Vertices Y"].default_value = n_rows
    row_node.inputs[1].default_value = n_rows
    col_node.inputs[1].default_value = n_rows

    r_list = [r(theta) if callable(r) else r for r, _ in rows]
    z_list = [z(theta) if callable(z) else z for _, z in rows]

    r_val = b.index_switch(row_node.outputs[0], r_list, "FLOAT")
    z_val = b.index_switch(row_node.outputs[0], z_list, "FLOAT")

    x = b.math("MULTIPLY", r_val, b.math("SINE", theta))
    y = b.math("MULTIPLY", r_val, b.math("COSINE", theta))
    return b.set_pos(grid_node.outputs["Mesh"], pos=b.combine_xyz(x, y, z_val))


def polygon_polar_radius(b: NodeBuilder, theta, half_flat, n_sides, phase=0.0):
    """Exact polar radius of a regular N-sided polygon with across-flats = 2*half_flat."""
    sector = b.math("DIVIDE", 2.0 * math.pi, n_sides)
    half_sec = b.math("MULTIPLY", sector, 0.5)
    t_phased = b.math("ADD", theta, phase) if phase != 0.0 else theta
    shifted = b.math("ADD", t_phased, half_sec)
    local = b.math("SUBTRACT", b.math("FLOORED_MODULO", shifted, sector), half_sec)
    cos_l = b.math("MAXIMUM", b.math("COSINE", local), 1e-4)
    return b.math("DIVIDE", half_flat, cos_l)


def bihex_12pt_polar_radius(b: NodeBuilder, theta, half_flat):
    """Exact 12-point bi-hex contour (union of two regular hexagons offset by 30 deg)."""
    r1 = polygon_polar_radius(b, theta, half_flat, 6, phase=0.0)
    r2 = polygon_polar_radius(b, theta, half_flat, 6, phase=math.pi / 6.0)
    return b.math("MAXIMUM", r1, r2)


def create_heads_group(
    quad_cap_tree: bpy.types.GeometryNodeTree,
    name: str = "Bolt_GN_Heads",
) -> bpy.types.GeometryNodeTree:
    """Create the bolt head sub-node-group outputting (Geometry, Top Z).

    Head Type Index mapping:
      0: Hex
      1: Cap
      2: Dome
      3: Countersink
      4: 12-Point
      5: None
    """
    tree = bpy.data.node_groups.get(name)
    if tree is None:
        tree = bpy.data.node_groups.new(name, "GeometryNodeTree")

    b = NodeBuilder(tree)

    head_type_idx = b.in_socket("Head Type Index", "NodeSocketInt", default=0, min_val=0)
    ring_verts = b.in_socket("Ring Verts", "NodeSocketInt", default=36, min_val=12)
    head_size = b.in_socket("Head Size", "NodeSocketFloat", default=0.010, min_val=1e-6, subtype="DISTANCE")
    head_height = b.in_socket("Head Height", "NodeSocketFloat", default=0.004, min_val=1e-6, subtype="DISTANCE")
    head_sides = b.in_socket("Head Sides", "NodeSocketInt", default=6, min_val=3, max_val=16)
    cs_angle = b.in_socket("Countersink Angle", "NodeSocketFloat", default=math.pi * 0.5, min_val=0.5, max_val=2.62, subtype="ANGLE")
    flange_dia = b.in_socket("Flange Diameter", "NodeSocketFloat", default=0.01022, min_val=1e-6, subtype="DISTANCE")
    shank_dia = b.in_socket("Shank Diameter", "NodeSocketFloat", default=0.006, min_val=1e-6, subtype="DISTANCE")
    hole_radius = b.in_socket("Hole Radius", "NodeSocketFloat", default=0.002, min_val=1e-6, subtype="DISTANCE")

    out_geo = b.out_socket("Geometry", "NodeSocketGeometry")
    out_top_z = b.out_socket("Top Z", "NodeSocketFloat")

    r_shank = b.math("MULTIPLY", shank_dia, 0.5)
    half_flat = b.math("MULTIPLY", head_size, 0.5)
    head_r = b.math("MAXIMUM", half_flat, b.math("MULTIPLY", r_shank, 1.05))

    # ------------------------------------------------------------------
    # 0. HEX (N-Sided) Head
    # ------------------------------------------------------------------
    top_bevel_r = b.math("MULTIPLY", half_flat, 1.0 - (0.05 / 8.0))
    undercut_h = b.math("MULTIPLY", half_flat, 0.05 / 8.0)
    shank_bevel = b.math("MULTIPLY", half_flat, 0.05 / 8.0)

    bevel_deg = b.math("MINIMUM", 45.0, b.math("MULTIPLY", 5.0, head_sides))
    tan_bevel = b.math("TANGENT", b.math("RADIANS", bevel_deg))

    half_sec_c = b.math("DIVIDE", math.pi, head_sides)
    r_corner_max = b.math("DIVIDE", half_flat, b.math("MAXIMUM", b.math("COSINE", half_sec_c), 0.1))
    z_bevel_max = b.math("MULTIPLY", b.math("MAXIMUM", b.math("SUBTRACT", r_corner_max, top_bevel_r), 0.0), tan_bevel)
    eff_hex_h = b.math("MAXIMUM", head_height, b.math("ADD", z_bevel_max, b.math("MULTIPLY", undercut_h, 2.5)))

    def _hex_rows(th):
        r_f = polygon_polar_radius(b, th, half_flat, head_sides)
        dr = b.math("MAXIMUM", b.math("SUBTRACT", r_f, top_bevel_r), 0.0)
        z_bevel = b.math("SUBTRACT", eff_hex_h, b.math("MULTIPLY", dr, tan_bevel))
        return [
            (hole_radius, eff_hex_h),
            (top_bevel_r, eff_hex_h),
            (r_f, z_bevel),
            (r_f, undercut_h),
            (top_bevel_r, undercut_h),
            (top_bevel_r, shank_bevel),
            (b.math("ADD", r_shank, shank_bevel), shank_bevel),
            (r_shank, 0.0),
        ]

    hex_geo = build_profile_revolve(b, ring_verts, _hex_rows)

    # ------------------------------------------------------------------
    # 1. CAP (Socket Head)
    # ------------------------------------------------------------------
    fillet_r = b.math("MINIMUM", b.math("MULTIPLY", head_r, 0.12), b.math("MULTIPLY", head_height, 0.25))
    bot_bevel = b.math("MULTIPLY", head_height, 0.03)
    cap_h = b.math("MAXIMUM", head_height, b.math("MULTIPLY", fillet_r, 2.5))

    cap_rows = [(hole_radius, cap_h)]
    for deg in (0.0, 22.5, 45.0, 67.5, 90.0):
        rad = math.radians(deg)
        r_pt = b.math("ADD", b.math("SUBTRACT", head_r, fillet_r), b.math("MULTIPLY", fillet_r, math.sin(rad)))
        z_pt = b.math("ADD", b.math("SUBTRACT", cap_h, fillet_r), b.math("MULTIPLY", fillet_r, math.cos(rad)))
        cap_rows.append((r_pt, z_pt))
    cap_rows.extend([
        (head_r, bot_bevel),
        (b.math("SUBTRACT", head_r, bot_bevel), 0.0),
        (r_shank, 0.0),
    ])
    cap_geo = build_profile_revolve(b, ring_verts, cap_rows)

    # ------------------------------------------------------------------
    # 2. DOME (Button Head)
    # ------------------------------------------------------------------
    dome_h = b.math("MAXIMUM", head_height, b.math("MULTIPLY", head_r, 0.25))
    dome_rim_h = b.math("MULTIPLY", dome_h, 0.14)
    dome_bev = b.math("MULTIPLY", dome_h, 0.03)
    dome_span_r = b.math("MAXIMUM", b.math("SUBTRACT", head_r, hole_radius), 1e-5)

    dome_rows = []
    for i in range(8):
        ang = (i / 7.0) * (math.pi * 0.5)
        r_pt = b.math("ADD", hole_radius, b.math("MULTIPLY", dome_span_r, math.sin(ang)))
        z_pt = b.math("ADD", dome_rim_h, b.math("MULTIPLY", b.math("SUBTRACT", dome_h, dome_rim_h), math.cos(ang)))
        dome_rows.append((r_pt, z_pt))
    dome_rows.extend([
        (head_r, dome_bev),
        (b.math("SUBTRACT", head_r, dome_bev), 0.0),
        (r_shank, 0.0),
    ])
    dome_geo = build_profile_revolve(b, ring_verts, dome_rows)

    # ------------------------------------------------------------------
    # 3. COUNTERSINK Head (ISO 10642 conical flat head)
    # ------------------------------------------------------------------
    cs_r = b.math("MAXIMUM", head_r, b.math("MULTIPLY", r_shank, 1.15))
    cs_top_r = b.math("MULTIPLY", cs_r, 0.03)
    half_ang = b.math("MULTIPLY", cs_angle, 0.5)
    tan_half = b.math("MAXIMUM", b.math("TANGENT", half_ang), 0.1)
    cs_cone_h = b.math("DIVIDE", b.math("SUBTRACT", cs_r, r_shank), tan_half)
    cs_h = b.math("ADD", cs_cone_h, cs_top_r)

    cs_rows = [(hole_radius, cs_h)]
    for deg in (0.0, 45.0, 90.0):
        rad = math.radians(deg)
        r_pt = b.math("ADD", b.math("SUBTRACT", cs_r, cs_top_r), b.math("MULTIPLY", cs_top_r, math.sin(rad)))
        z_pt = b.math("ADD", b.math("SUBTRACT", cs_h, cs_top_r), b.math("MULTIPLY", cs_top_r, math.cos(rad)))
        cs_rows.append((r_pt, z_pt))
    cs_rows.append((r_shank, 0.0))
    cs_geo = build_profile_revolve(b, ring_verts, cs_rows)

    # ------------------------------------------------------------------
    # 4. 12-POINT Flange Head (Bi-hex star upper + circular washer flange)
    # ------------------------------------------------------------------
    p12_half = b.math("MULTIPLY", head_size, 0.38)  # 12-pt flat sits inside flange
    p12_bevel_r = b.math("MULTIPLY", p12_half, 0.96)
    p12_flange_r = b.math("MAXIMUM", b.math("MULTIPLY", flange_dia, 0.5), b.math("MULTIPLY", p12_half, 1.25))
    p12_h = b.math("MAXIMUM", head_height, b.math("MULTIPLY", head_size, 0.05))
    p12_flange_h = b.math("MULTIPLY", p12_h, 0.24)
    p12_taper_top_z = b.math("MULTIPLY", p12_h, 0.36)
    p12_bev_z = b.math("MULTIPLY", p12_h, 0.03)
    p12_top_drop = b.math("MULTIPLY", p12_h, 0.08)

    def _p12_rows(th):
        r_f = bihex_12pt_polar_radius(b, th, p12_half)
        frac = b.clamp(
            b.math("DIVIDE", b.math("SUBTRACT", r_f, p12_bevel_r), b.math("MAXIMUM", b.math("MULTIPLY", p12_half, 0.2), 1e-6)),
            0.0,
            1.0,
        )
        z_chamf = b.math("SUBTRACT", p12_h, b.math("MULTIPLY", frac, p12_top_drop))
        return [
            (hole_radius, p12_h),
            (p12_bevel_r, p12_h),
            (r_f, z_chamf),
            (r_f, p12_taper_top_z),
            (p12_flange_r, p12_flange_h),
            (p12_flange_r, p12_bev_z),
            (b.math("SUBTRACT", p12_flange_r, p12_bev_z), 0.0),
            (r_shank, 0.0),
        ]

    p12_geo = build_profile_revolve(b, ring_verts, _p12_rows)

    # ------------------------------------------------------------------
    # 5. NONE (Headless stud / threaded rod)
    # ------------------------------------------------------------------
    none_geo = b.group(
        quad_cap_tree,
        **{
            "Ring Verts": ring_verts,
            "Radius": r_shank,
            "Z": 0.0,
            "Flip Normal": False,
        },
    ).outputs["Geometry"]

    out_g = b.index_switch(
        head_type_idx,
        [hex_geo, cap_geo, dome_geo, cs_geo, p12_geo, none_geo],
        data_type="GEOMETRY",
    )
    out_z = b.index_switch(
        head_type_idx,
        [eff_hex_h, cap_h, dome_h, cs_h, p12_h, 0.0],
        data_type="FLOAT",
    )

    b.link(out_g, out_geo)
    b.link(out_z, out_top_z)
    return tree
