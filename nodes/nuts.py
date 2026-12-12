# SPDX-License-Identifier: GPL-3.0-or-later
"""Pure-quad Nut generators (Hex, Lock/Nyloc with Nylon Insert, 12-Point) + Internal Thread.

Topology invariants:
- Bottom bearing face sits at Z = 0; nut body grows upward along +Z.
- Outer shell connects at top (R_maj, eff_height) and bottom (R_maj, 0) to
  Bolt_GN_InternalThread 1:1, forming a watertight genus-1 pure-quad manifold.
- Lock nut adds a crimped upper metal collar (continuous with the hex body) and
  a separate watertight pure-quad Nylon insert ring with its own material slot.
"""

import math
import bpy
from .builder import NodeBuilder
from .heads import bihex_12pt_polar_radius, build_profile_revolve, polygon_polar_radius


def create_nuts_group(
    internal_thread_tree: bpy.types.GeometryNodeTree,
    quad_cap_tree: bpy.types.GeometryNodeTree,
    name: str = "Bolt_GN_Nuts",
) -> bpy.types.GeometryNodeTree:
    """Create the nut sub-node-group outputting Geometry.

    Nut Type Index mapping:
      0: Hex
      1: Lock (Nyloc)
      2: 12-Point
      3: Cylinder (open-through round nut / sleeve)
      4: Cap (closed-top cylindrical cap nut / bottle cap)
    """
    tree = bpy.data.node_groups.get(name)
    if tree is None:
        tree = bpy.data.node_groups.new(name, "GeometryNodeTree")

    b = NodeBuilder(tree)

    nut_type_idx = b.in_socket("Nut Type Index", "NodeSocketInt", default=0, min_val=0)
    ring_verts = b.in_socket("Ring Verts", "NodeSocketInt", default=36, min_val=12)
    nut_size = b.in_socket("Nut Size", "NodeSocketFloat", default=0.010, min_val=1e-6, subtype="DISTANCE")
    thread_height = b.in_socket("Thread Height", "NodeSocketFloat", default=0.005, min_val=1e-6, subtype="DISTANCE")
    cap_thickness = b.in_socket("Cap Thickness", "NodeSocketFloat", default=0.002, min_val=1e-6, subtype="DISTANCE")
    nut_sides = b.in_socket("Nut Sides", "NodeSocketInt", default=6, min_val=3, max_val=16)
    flange_dia = b.in_socket("Flange Diameter", "NodeSocketFloat", default=0.0105, min_val=1e-6, subtype="DISTANCE")
    major_dia = b.in_socket("Major Diameter", "NodeSocketFloat", default=0.006, min_val=1e-6, subtype="DISTANCE")
    minor_dia = b.in_socket("Minor Diameter", "NodeSocketFloat", default=0.004917, min_val=1e-6, subtype="DISTANCE")
    pitch = b.in_socket("Pitch", "NodeSocketFloat", default=0.001, min_val=1e-6, subtype="DISTANCE")
    crest_pct = b.in_socket("Crest Percent", "NodeSocketFloat", default=12.5, min_val=1.0, max_val=80.0)
    root_pct = b.in_socket("Root Percent", "NodeSocketFloat", default=25.0, min_val=1.0, max_val=80.0)
    runout = b.in_socket("Runout", "NodeSocketFloat", default=0.45, min_val=0.10, max_val=1.0)

    out_geo = b.out_socket("Geometry", "NodeSocketGeometry")

    r_maj = b.math("MULTIPLY", major_dia, 0.5)
    r_min = b.math("MULTIPLY", minor_dia, 0.5)
    half_flat = b.math("MAXIMUM", b.math("MULTIPLY", nut_size, 0.5), b.math("MULTIPLY", r_maj, 1.15))

    # ------------------------------------------------------------------
    # Shared chamfer math for Hex & Lock nuts
    # ------------------------------------------------------------------
    bevel_r = b.math("MAXIMUM", b.math("SUBTRACT", half_flat, b.math("MULTIPLY", half_flat, 0.02)), b.math("MULTIPLY", r_maj, 1.05))
    bevel_deg = b.math("MINIMUM", 45.0, b.math("MULTIPLY", 5.0, nut_sides))
    tan_bevel = b.math("TANGENT", b.math("RADIANS", bevel_deg))

    half_sec = b.math("DIVIDE", math.pi, nut_sides)
    r_corner = b.math("DIVIDE", half_flat, b.math("MAXIMUM", b.math("COSINE", half_sec), 0.1))
    z_bev_max = b.math("MULTIPLY", b.math("MAXIMUM", b.math("SUBTRACT", r_corner, bevel_r), 0.0), tan_bevel)
    eff_hex_h = b.math("MAXIMUM", thread_height, b.math("MULTIPLY", z_bev_max, 2.4))

    def _hex_rows(th):
        r_f = polygon_polar_radius(b, th, half_flat, nut_sides)
        dr = b.math("MAXIMUM", b.math("SUBTRACT", r_f, bevel_r), 0.0)
        z_top_bev = b.math("SUBTRACT", eff_hex_h, b.math("MULTIPLY", dr, tan_bevel))
        z_bot_bev = b.math("MULTIPLY", dr, tan_bevel)
        return [
            (r_maj, eff_hex_h),
            (bevel_r, eff_hex_h),
            (r_f, z_top_bev),
            (r_f, z_bot_bev),
            (bevel_r, 0.0),
            (r_maj, 0.0),
        ]

    # ------------------------------------------------------------------
    # 0. HEX Nut outer body (connects (r_maj, eff_hex_h) -> outer -> (r_maj, 0))
    # ------------------------------------------------------------------
    hex_body = build_profile_revolve(b, ring_verts, _hex_rows)

    # ------------------------------------------------------------------
    # 1. LOCK Nut (Nyloc): Hex body + crimped metal collar + separate Nylon ring
    # ------------------------------------------------------------------
    collar_h = b.math("MULTIPLY", bevel_r, 0.42)
    collar_r = b.math("MULTIPLY", bevel_r, 0.94)
    collar_rim_r = b.math("MAXIMUM", b.math("MULTIPLY", bevel_r, 0.74), b.math("MULTIPLY", r_maj, 1.08))
    collar_lip_h = b.math("MULTIPLY", collar_h, 0.22)
    z_col_top = b.math("ADD", eff_hex_h, collar_h)
    z_col_mid = b.math("ADD", eff_hex_h, b.math("MULTIPLY", collar_h, 0.58))
    z_col_in = b.math("SUBTRACT", z_col_top, collar_lip_h)

    # Metal shell goes continuously from internal thread top (r_maj, eff_hex_h),
    # up inside collar wall, over crimped lip, down collar outer curve, down hex flats, to (r_maj, 0)!
    def _lock_metal_rows(th):
        r_f = polygon_polar_radius(b, th, half_flat, nut_sides)
        dr = b.math("MAXIMUM", b.math("SUBTRACT", r_f, bevel_r), 0.0)
        z_top_bev = b.math("SUBTRACT", eff_hex_h, b.math("MULTIPLY", dr, tan_bevel))
        z_bot_bev = b.math("MULTIPLY", dr, tan_bevel)
        return [
            (r_maj, eff_hex_h),
            (collar_rim_r, eff_hex_h),
            (collar_rim_r, z_col_in),
            (collar_rim_r, z_col_top),
            (b.mix(0.55, collar_rim_r, collar_r), z_col_top),
            (collar_r, z_col_mid),
            (bevel_r, eff_hex_h),
            (r_f, z_top_bev),
            (r_f, z_bot_bev),
            (bevel_r, 0.0),
            (r_maj, 0.0),
        ]

    lock_body = build_profile_revolve(b, ring_verts, _lock_metal_rows)

    # Separate closed watertight pure-quad Nylon insert ring (torus cross-section!)
    nylon_r_out = b.math("MULTIPLY", collar_rim_r, 0.99)
    nylon_r_in = b.math("MULTIPLY", r_min, 0.98)
    nylon_z_bot = b.math("ADD", eff_hex_h, b.math("MULTIPLY", collar_h, 0.04))
    nylon_z_top = b.math("SUBTRACT", z_col_top, b.math("MULTIPLY", collar_lip_h, 0.55))
    nylon_bev = b.math("MULTIPLY", b.math("SUBTRACT", nylon_z_top, nylon_z_bot), 0.18)

    # Closed rectangular loop traced clockwise in (R, Z) -> strictly outward normals!
    nylon_rows = [
        (b.math("ADD", nylon_r_in, nylon_bev), nylon_z_top),
        (nylon_r_out, nylon_z_top),
        (nylon_r_out, nylon_z_bot),
        (b.math("ADD", nylon_r_in, nylon_bev), nylon_z_bot),
        (nylon_r_in, b.math("ADD", nylon_z_bot, nylon_bev)),
        (nylon_r_in, b.math("SUBTRACT", nylon_z_top, nylon_bev)),
        (b.math("ADD", nylon_r_in, nylon_bev), nylon_z_top),  # closes torus loop cleanly
    ]
    nylon_ring = build_profile_revolve(b, ring_verts, nylon_rows)
    empty_geo = b.add("GeometryNodeJoinGeometry").outputs["Geometry"]

    # ------------------------------------------------------------------
    # 2. 12-POINT Nut (Bi-hex upper + circular bottom flange)
    # ------------------------------------------------------------------
    p12_half = b.math("MAXIMUM", b.math("MULTIPLY", nut_size, 0.38), b.math("MULTIPLY", r_maj, 1.12))
    p12_bev_r = b.math("MULTIPLY", p12_half, 0.96)
    p12_flange_r = b.math("MAXIMUM", b.math("MULTIPLY", flange_dia, 0.5), b.math("MULTIPLY", p12_half, 1.25))
    p12_h = b.math("MAXIMUM", thread_height, b.math("MULTIPLY", nut_size, 0.05))
    p12_flange_h = b.math("MULTIPLY", p12_h, 0.24)
    p12_taper_z = b.math("MULTIPLY", p12_h, 0.36)
    p12_bev_z = b.math("MULTIPLY", p12_h, 0.03)
    p12_top_drop = b.math("MULTIPLY", p12_h, 0.08)

    def _p12_rows(th):
        r_f = bihex_12pt_polar_radius(b, th, p12_half)
        frac = b.clamp(
            b.math("DIVIDE", b.math("SUBTRACT", r_f, p12_bev_r), b.math("MAXIMUM", b.math("MULTIPLY", p12_half, 0.2), 1e-6)),
            0.0,
            1.0,
        )
        z_chamf = b.math("SUBTRACT", p12_h, b.math("MULTIPLY", frac, p12_top_drop))
        return [
            (r_maj, p12_h),
            (p12_bev_r, p12_h),
            (r_f, z_chamf),
            (r_f, p12_taper_z),
            (p12_flange_r, p12_flange_h),
            (p12_flange_r, p12_bev_z),
            (b.math("SUBTRACT", p12_flange_r, p12_bev_z), 0.0),
            (r_maj, 0.0),
        ]

    p12_body = build_profile_revolve(b, ring_verts, _p12_rows)

    # ------------------------------------------------------------------
    # 3. CYLINDER Nut (Open-through round nut with Cap-style top fillet)
    # ------------------------------------------------------------------
    cyl_fillet_r = b.math("MINIMUM", b.math("MULTIPLY", half_flat, 0.12), b.math("MULTIPLY", thread_height, 0.25))
    cyl_bot_bev = b.math("MULTIPLY", thread_height, 0.03)
    cyl_h = b.math("MAXIMUM", thread_height, b.math("MULTIPLY", cyl_fillet_r, 2.5))
    cyl_top_r = b.math("SUBTRACT", half_flat, cyl_fillet_r)

    cyl_arc_rows = []
    for deg in (0.0, 22.5, 45.0, 67.5, 90.0):
        rad = math.radians(deg)
        r_pt = b.math("ADD", cyl_top_r, b.math("MULTIPLY", cyl_fillet_r, math.sin(rad)))
        z_pt = b.math("ADD", b.math("SUBTRACT", cyl_h, cyl_fillet_r), b.math("MULTIPLY", cyl_fillet_r, math.cos(rad)))
        cyl_arc_rows.append((r_pt, z_pt))

    cyl_lower_rows = [
        (half_flat, cyl_bot_bev),
        (b.math("SUBTRACT", half_flat, cyl_bot_bev), 0.0),
        (r_maj, 0.0),
    ]

    cyl_body = build_profile_revolve(b, ring_verts, [(r_maj, cyl_h)] + cyl_arc_rows + cyl_lower_rows)

    # ------------------------------------------------------------------
    # 4. CAP Nut (Closed-top cylindrical cap / bottle cap, pure-quad genus-0)
    #    Thread Height = interior cavity height; Cap Thickness sits on top.
    # ------------------------------------------------------------------
    lid_t = b.math("MAXIMUM", cap_thickness, 1e-5)
    cap_int_h = thread_height
    cap_ext_h = b.math("ADD", cap_int_h, lid_t)
    cap_fillet_r = b.math("MINIMUM", b.math("MULTIPLY", half_flat, 0.12), b.math("MULTIPLY", cap_ext_h, 0.25))
    cap_bot_bev = b.math("MULTIPLY", cap_ext_h, 0.03)
    cap_top_r = b.math("SUBTRACT", half_flat, cap_fillet_r)

    cap_arc_rows = []
    for deg in (0.0, 22.5, 45.0, 67.5, 90.0):
        rad = math.radians(deg)
        r_pt = b.math("ADD", cap_top_r, b.math("MULTIPLY", cap_fillet_r, math.sin(rad)))
        z_pt = b.math("ADD", b.math("SUBTRACT", cap_ext_h, cap_fillet_r), b.math("MULTIPLY", cap_fillet_r, math.cos(rad)))
        cap_arc_rows.append((r_pt, z_pt))

    cap_lower_rows = [
        (half_flat, cap_bot_bev),
        (b.math("SUBTRACT", half_flat, cap_bot_bev), 0.0),
        (r_maj, 0.0),
    ]

    cap_outer_shell = build_profile_revolve(b, ring_verts, cap_arc_rows + cap_lower_rows)
    cap_top_disk = b.group(
        quad_cap_tree,
        **{
            "Ring Verts": ring_verts,
            "Radius": cap_top_r,
            "Z": cap_ext_h,
            "Flip Normal": False,
        },
    ).outputs["Geometry"]
    cap_inner_ceiling = b.group(
        quad_cap_tree,
        **{
            "Ring Verts": ring_verts,
            "Radius": r_maj,
            "Z": cap_int_h,
            "Flip Normal": True,
        },
    ).outputs["Geometry"]
    cap_body = b.join(cap_outer_shell, cap_top_disk, cap_inner_ceiling)

    # Select body & matching internal thread height
    nut_body = b.index_switch(nut_type_idx, [hex_body, lock_body, p12_body, cyl_body, cap_body], data_type="GEOMETRY")
    thread_h = b.index_switch(nut_type_idx, [eff_hex_h, eff_hex_h, p12_h, cyl_h, cap_int_h], data_type="FLOAT")
    nylon_out = b.index_switch(nut_type_idx, [empty_geo, nylon_ring, empty_geo, empty_geo, empty_geo], data_type="GEOMETRY")

    int_thread = b.group(
        internal_thread_tree,
        **{
            "Ring Verts": ring_verts,
            "Height": thread_h,
            "Major Diameter": major_dia,
            "Minor Diameter": minor_dia,
            "Pitch": pitch,
            "Crest Percent": crest_pct,
            "Root Percent": root_pct,
            "Runout": runout,
        },
    ).outputs["Geometry"]

    metal_joined = b.join(nut_body, int_thread)
    merge_dist = b.math("MULTIPLY", b.math("MINIMUM", pitch, nut_size), 1e-4)
    metal_welded = b.merge(metal_joined, merge_dist)
    nylon_welded = b.merge(nylon_out, merge_dist)

    b.link(b.join(metal_welded, nylon_welded), out_geo)
    return tree
