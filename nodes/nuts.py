# SPDX-License-Identifier: GPL-3.0-or-later
"""Pure-quad Nut generators (Hex, Lock/Nyloc with Nylon Insert, 12-Point) + Internal Thread.

Local Z = 0 is the opening. Body and bore share the same nominal depth.
The main tree translates the complete assembly to the requested opening.
- Tail features sit at the -Z tip end (matching Bolt's tip):
  * Cap clearance deepens the blind bore without moving the outer base.
  * Lock nut crimped metal collar & separate Nylon insert ring sit at the -Z end.
  * 12-Point circular bearing flange sits at Z = 0 with bi-hex body extending along -Z.
- Exterior dimensions and the nominal thread span are independent of clearance.
"""

import math
import bpy
from ..presets import DEFAULT_DEPTH_RUNOUT, DEFAULT_END_LENGTH, DEFAULT_WIDTH_RUNOUT
from .builder import NodeBuilder
from .heads import bihex_12pt_polar_radius, build_profile_revolve, polygon_polar_radius
from .thread import apply_taper, taper_slope


def nut_shell(b, kind, diameter, major, shank, height, lid):
    """Resolve exterior dimensions before clearance, reserving 10% at the narrowest rim."""
    bore = b.math("MULTIPLY", b.math("MAXIMUM", major, shank), 0.5)
    radius = b.math("MAXIMUM", b.math("MULTIPLY", diameter, 0.5), b.math("MULTIPLY", bore, 1.15))
    p12 = b.math("MAXIMUM", b.math("MULTIPLY", diameter, 0.38), b.math("MULTIPLY", bore, 1.12))
    bevel = b.math("MULTIPLY", radius, 0.98)
    collar = b.math("MAXIMUM", b.math("MULTIPLY", bevel, 0.74), b.math("MULTIPLY", bore, 1.08))
    cap = b.cmp("EQUAL", kind, 4, "INT")
    outer_h = b.switch(cap, height, b.math("ADD", height, lid))
    wall = b.math("SUBTRACT", radius, bore)
    entry = b.math("MINIMUM", b.math("MULTIPLY", outer_h, 0.03), b.math("MULTIPLY", wall, 0.45))
    fillet = b.math("MINIMUM", b.math("MULTIPLY", radius, 0.12), b.math("MULTIPLY", outer_h, 0.25))
    # The cap's lower fillet stays below the nominal floor.
    fillet = b.switch(cap, fillet, b.math("MINIMUM", fillet, lid))
    top = b.math("SUBTRACT", radius, entry)
    bottom = b.math("SUBTRACT", radius, fillet)
    rim = b.index_switch(kind, [
        bevel, collar, b.math("MULTIPLY", p12, 0.96), b.math("MINIMUM", top, bottom), top,
    ], data_type="FLOAT")
    budget = b.math("MULTIPLY", b.math("SUBTRACT", rim, bore), 0.9)
    return budget, {
        "Shell Radius": b.switch(b.cmp("EQUAL", kind, 2, "INT"), radius, p12),
        "Flange Radius": b.math("MAXIMUM", radius, b.math("MULTIPLY", p12, 1.25)),
        "Nominal Bore": bore, "Collar Radius": collar, "Entry Bevel": entry, "Fillet": fillet,
    }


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
    half_flat = b.in_socket("Shell Radius", "NodeSocketFloat", default=0.005, subtype="DISTANCE")
    p12_flange_r = b.in_socket("Flange Radius", "NodeSocketFloat", default=0.005, subtype="DISTANCE")
    r_cavity_max = b.in_socket("Nominal Bore", "NodeSocketFloat", default=0.003, subtype="DISTANCE")
    collar_rim_r = b.in_socket("Collar Radius", "NodeSocketFloat", default=0.0036, subtype="DISTANCE")
    entry = b.in_socket("Entry Bevel", "NodeSocketFloat", default=0.00015, subtype="DISTANCE")
    fillet = b.in_socket("Fillet", "NodeSocketFloat", default=0.0006, subtype="DISTANCE")
    shank_len = b.in_socket("Shank Length", "NodeSocketFloat", default=0.0, min_val=0.0, subtype="DISTANCE")
    shank_dia = b.in_socket("Shank Diameter", "NodeSocketFloat", default=0.006, min_val=1e-6, subtype="DISTANCE")
    phase_pad = b.in_socket("Phase Pad", "NodeSocketFloat", default=0.0)
    thread_h = b.in_socket("Thread Height", "NodeSocketFloat", default=0.005, min_val=0.0, subtype="DISTANCE")
    total_h = b.in_socket("Total Height", "NodeSocketFloat", default=0.005, min_val=1e-6, subtype="DISTANCE")
    cap_thickness = b.in_socket("Cap Thickness", "NodeSocketFloat", default=0.002, min_val=1e-6, subtype="DISTANCE")
    floor_clearance = b.in_socket("Floor Clearance", "NodeSocketFloat", default=0.0, min_val=0.0, subtype="DISTANCE")
    nut_sides = b.in_socket("Nut Sides", "NodeSocketInt", default=6, min_val=3, max_val=16)
    major_dia = b.in_socket("Major Diameter", "NodeSocketFloat", default=0.006, min_val=1e-6, subtype="DISTANCE")
    minor_dia = b.in_socket("Minor Diameter", "NodeSocketFloat", default=0.004917, min_val=1e-6, subtype="DISTANCE")
    pitch = b.in_socket("Pitch", "NodeSocketFloat", default=0.001, min_val=1e-6, subtype="DISTANCE")
    crest_frac = b.in_socket("Crest Fraction", "NodeSocketFloat", default=0.125)
    crest_chamfer = b.in_socket("Crest Chamfer", "NodeSocketFloat", default=0.0, min_val=0.0, max_val=1.0)
    root_frac = b.in_socket("Root Fraction", "NodeSocketFloat", default=0.25)
    upper_frac = b.in_socket("Upper Fraction", "NodeSocketFloat", default=0.3125)
    lower_frac = b.in_socket("Lower Fraction", "NodeSocketFloat", default=0.3125)
    top_gap = b.in_socket("Top Gap", "NodeSocketFloat")
    top_extent = b.in_socket("Top Extent", "NodeSocketFloat", default=0.4375)
    margin = b.in_socket("Transition Margin", "NodeSocketFloat")
    depth_runout = b.in_socket("Depth Runout", "NodeSocketFloat", default=DEFAULT_DEPTH_RUNOUT, min_val=0.0, max_val=1.0)
    width_runout = b.in_socket("Width Runout", "NodeSocketFloat", default=DEFAULT_WIDTH_RUNOUT, min_val=0.0, max_val=1.0)
    end_length = b.in_socket("End Length", "NodeSocketFloat", default=DEFAULT_END_LENGTH, min_val=0.0, subtype="DISTANCE")
    end_phase_offset = b.in_socket("End Phase Offset", "NodeSocketFloat", default=0.0, min_val=0.0, max_val=0.5)
    profile_span = b.in_socket("Profile Span", "NodeSocketFloat", default=0.0, min_val=0.0)

    out_geo = b.out_socket("Geometry", "NodeSocketGeometry")

    r_maj = b.math("MULTIPLY", major_dia, 0.5)
    r_min = b.math("MULTIPLY", minor_dia, 0.5)
    r_shank = b.math("MULTIPLY", shank_dia, 0.5)

    r_top = r_shank

    # ------------------------------------------------------------------
    # Shared chamfer math for Hex & Lock nuts
    # ------------------------------------------------------------------
    bevel_r = b.math("MULTIPLY", half_flat, 0.98)
    bevel_deg = b.math("MINIMUM", 45.0, b.math("MULTIPLY", 5.0, nut_sides))
    tan_bevel = b.math("TANGENT", b.math("RADIANS", bevel_deg))

    bevel_limit = b.math("DIVIDE", total_h, 2.4)
    z_hex_bot = b.math("MULTIPLY", total_h, -1.0)
    is_cap = b.cmp("EQUAL", nut_type_idx, 4, "INT")
    cap_top_r = b.math("SUBTRACT", half_flat, fillet)
    # Bound the blind floor by the outer fillet chord, before taper narrows the bore.
    rim_loss = b.math("MAXIMUM", 0.0, b.math("SUBTRACT", r_maj, cap_top_r))
    floor_budget = b.math("MULTIPLY", 0.9, b.math("SUBTRACT", cap_thickness, rim_loss))
    floor_drop = b.switch(is_cap, 0.0, b.math("MINIMUM", floor_clearance, floor_budget))
    bore_depth = b.math("ADD", total_h, floor_drop)
    bore_end_z = b.math("MULTIPLY", bore_depth, -1.0)
    slope = taper_slope(b, bore_depth, b.math("MINIMUM", r_shank, r_min))
    radius_drop = b.math("MULTIPLY", slope, bore_depth)
    r_exit = b.math("SUBTRACT", r_maj, radius_drop)

    def _hex_rows(th):
        r_f = polygon_polar_radius(b, th, half_flat, nut_sides)
        dr = b.math("MAXIMUM", b.math("SUBTRACT", r_f, bevel_r), 0.0)
        z_bev = b.math("MINIMUM", bevel_limit, b.math("MULTIPLY", dr, tan_bevel))
        z_top_bev = b.math("MULTIPLY", z_bev, -1.0)
        z_bot_bev = b.math("ADD", z_hex_bot, z_bev)
        return [
            (r_top, 0.0),
            (bevel_r, 0.0),
            (r_f, z_top_bev),
            (r_f, z_bot_bev),
            (bevel_r, z_hex_bot),
            (r_exit, z_hex_bot),
        ]

    # ------------------------------------------------------------------
    # 0. HEX Nut outer body (connects (r_top, 0) -> outer -> (r_exit, -total_h))
    # ------------------------------------------------------------------
    hex_body = build_profile_revolve(b, ring_verts, _hex_rows)

    # ------------------------------------------------------------------
    # 1. LOCK Nut (Nyloc): Hex body in [-total_h, 0] + crimped collar & Nylon ring at -Z tip end
    # ------------------------------------------------------------------
    collar_h = b.math("MULTIPLY", bevel_r, 0.42)
    collar_r = b.math("MULTIPLY", bevel_r, 0.94)
    collar_lip_h = b.math("MULTIPLY", collar_h, 0.22)
    z_col_bot = b.math("SUBTRACT", z_hex_bot, collar_h)
    z_col_mid = b.math("SUBTRACT", z_hex_bot, b.math("MULTIPLY", collar_h, 0.58))
    z_col_in = b.math("ADD", z_col_bot, collar_lip_h)

    # Metal shell goes continuously from entry (r_top, 0), down hex flats,
    # down collar outer curve, around crimped bottom lip, up inside collar wall, to (r_exit, z_hex_bot).
    def _lock_metal_rows(th):
        r_f = polygon_polar_radius(b, th, half_flat, nut_sides)
        dr = b.math("MAXIMUM", b.math("SUBTRACT", r_f, bevel_r), 0.0)
        z_bev = b.math("MINIMUM", bevel_limit, b.math("MULTIPLY", dr, tan_bevel))
        z_top_bev = b.math("MULTIPLY", z_bev, -1.0)
        z_bot_bev = b.math("ADD", z_hex_bot, z_bev)
        return [
            (r_top, 0.0),
            (bevel_r, 0.0),
            (r_f, z_top_bev),
            (r_f, z_bot_bev),
            (bevel_r, z_hex_bot),
            (collar_r, z_col_mid),
            (b.mix(0.55, collar_rim_r, collar_r), z_col_bot),
            (collar_rim_r, z_col_bot),
            (collar_rim_r, z_col_in),
            (collar_rim_r, z_hex_bot),
            (r_exit, z_hex_bot),
        ]

    lock_body = build_profile_revolve(b, ring_verts, _lock_metal_rows)

    # Separate closed watertight pure-quad Nylon insert ring (inside -Z collar)
    nylon_r_out = b.math("MULTIPLY", collar_rim_r, 0.99)
    nylon_r_in = b.math("MULTIPLY", b.math("SUBTRACT", r_min, radius_drop), 0.98)
    nylon_z_top = b.math("SUBTRACT", z_hex_bot, b.math("MULTIPLY", collar_h, 0.04))
    nylon_z_bot = b.math("ADD", z_col_bot, b.math("MULTIPLY", collar_lip_h, 0.55))
    nylon_bev = b.math("MINIMUM", b.math("MULTIPLY", b.math("SUBTRACT", nylon_z_top, nylon_z_bot), 0.18),
                       b.math("MULTIPLY", b.math("SUBTRACT", nylon_r_out, nylon_r_in), 0.45))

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
    # 2. 12-POINT Nut (Circular bearing flange at Z=0 + bi-hex lower in [-total_h, 0])
    # ------------------------------------------------------------------
    p12_half = half_flat
    p12_bev_r = b.math("MULTIPLY", p12_half, 0.96)
    p12_flange_h = b.math("MINIMUM", b.math("MULTIPLY", p12_flange_r, 0.20), b.math("MULTIPLY", total_h, 0.24))
    p12_taper_z = b.math("MULTIPLY", p12_flange_h, 1.5)
    p12_bev_z = b.math(
        "MINIMUM",
        b.math("MULTIPLY", p12_flange_h, 0.125),
        b.math("MULTIPLY", b.math("SUBTRACT", p12_flange_r, r_cavity_max), 0.45),
    )
    p12_top_drop = b.math("MINIMUM", b.math("MULTIPLY", p12_flange_r, 0.064), b.math("MULTIPLY", total_h, 0.08))

    z_p12_bot = b.math("MULTIPLY", total_h, -1.0)
    z_p12_bev = b.math("MULTIPLY", p12_bev_z, -1.0)
    z_p12_flange = b.math("MULTIPLY", p12_flange_h, -1.0)
    z_p12_taper = b.math("MULTIPLY", p12_taper_z, -1.0)

    def _p12_rows(th):
        r_f = bihex_12pt_polar_radius(b, th, p12_half)
        frac = b.clamp(
            b.math("DIVIDE", b.math("SUBTRACT", r_f, p12_bev_r), b.math("MAXIMUM", b.math("MULTIPLY", p12_half, 0.2), 1e-6)),
            0.0,
            1.0,
        )
        z_chamf = b.math("ADD", z_p12_bot, b.math("MULTIPLY", frac, p12_top_drop))
        return [
            (r_top, 0.0),
            (b.math("SUBTRACT", p12_flange_r, p12_bev_z), 0.0),
            (p12_flange_r, z_p12_bev),
            (p12_flange_r, z_p12_flange),
            (r_f, z_p12_taper),
            (r_f, z_chamf),
            (p12_bev_r, z_p12_bot),
            (r_exit, z_p12_bot),
        ]

    p12_body = build_profile_revolve(b, ring_verts, _p12_rows)

    # ------------------------------------------------------------------
    # 3. CYLINDER Nut (Open-through round nut: bevel at Z=0 entry, fillet at -Z tip end)
    # ------------------------------------------------------------------
    z_cap_ext_bot = b.math("SUBTRACT", z_hex_bot, cap_thickness)
    z_round_bot = b.switch(is_cap, z_hex_bot, z_cap_ext_bot)
    arc_center = b.math("ADD", z_round_bot, fillet)
    round_rows = [
        (r_top, 0.0),
        (b.math("SUBTRACT", half_flat, entry), 0.0),
        (half_flat, b.math("MULTIPLY", entry, -1.0)),
    ]
    for deg in (90.0, 67.5, 45.0, 22.5, 0.0):
        rad = math.radians(deg)
        r_pt = b.math("ADD", cap_top_r, b.math("MULTIPLY", fillet, math.sin(rad)))
        z_pt = b.math("SUBTRACT", arc_center, b.math("MULTIPLY", fillet, math.cos(rad)))
        round_rows.append((r_pt, z_pt))
    cyl_body = build_profile_revolve(b, ring_verts, round_rows + [(r_exit, z_round_bot)])

    # ------------------------------------------------------------------
    # 4. CAP Nut (Closed-bottom cylindrical cap nut, pure-quad genus-0)
    # ------------------------------------------------------------------
    cap_outer_shell = build_profile_revolve(b, ring_verts, round_rows)
    cap_outer_disk = b.group(
        quad_cap_tree,
        **{
            "Ring Verts": ring_verts,
            "Radius": cap_top_r,
            "Z": z_cap_ext_bot,
            "Flip Normal": True,
        },
    ).outputs["Geometry"]
    cap_inner_floor = b.group(
        quad_cap_tree,
        **{
            "Ring Verts": ring_verts,
            "Radius": r_exit,
            "Z": bore_end_z,
            "Flip Normal": False,
        },
    ).outputs["Geometry"]
    cap_body = b.join(cap_outer_shell, cap_outer_disk, cap_inner_floor)

    # Select body & matching internal thread height
    nut_body = b.index_switch(nut_type_idx, [hex_body, lock_body, p12_body, cyl_body, cap_body], data_type="GEOMETRY")
    nylon_out = b.index_switch(nut_type_idx, [empty_geo, nylon_ring, empty_geo, empty_geo, empty_geo], data_type="GEOMETRY")

    int_thread = b.group(
        internal_thread_tree,
        **{
            "Ring Verts": ring_verts,
            "Shank Length": shank_len,
            "Shank Diameter": shank_dia,
            "Thread Height": thread_h,
            "Total Height": total_h,
            "Bore End Z": bore_end_z,
            "Phase Pad": phase_pad,
            "Major Diameter": major_dia,
            "Minor Diameter": minor_dia,
            "Pitch": pitch,
            "Crest Fraction": crest_frac,
            "Crest Chamfer": crest_chamfer,
            "Root Fraction": root_frac,
            "Upper Fraction": upper_frac,
            "Lower Fraction": lower_frac,
            "Top Gap": top_gap,
            "Top Extent": top_extent,
            "Transition Margin": margin,
            "Depth Runout": depth_runout,
            "Width Runout": width_runout,
            "End Length": end_length,
            "End Phase Offset": end_phase_offset,
            "Profile Span": profile_span,
        },
    ).outputs["Geometry"]

    metal_joined = b.join(nut_body, apply_taper(b, int_thread, slope))
    merge_dist = b.math("MULTIPLY", b.math("MINIMUM", pitch, half_flat), 1e-4)
    metal_welded = b.merge(metal_joined, merge_dist)
    nylon_welded = b.merge(nylon_out, merge_dist)

    b.link(b.join(metal_welded, nylon_welded), out_geo)
    return tree
