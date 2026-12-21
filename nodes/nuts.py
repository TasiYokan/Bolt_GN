# SPDX-License-Identifier: GPL-3.0-or-later
"""Pure-quad Nut generators (Hex, Lock/Nyloc with Nylon Insert, 12-Point) + Internal Thread.

Topology invariants (Bolt <-> Nut fastener duality around Z = 0):
- Z = 0 is the shared bearing / entry plane (Bolt underside of head <-> Nut entry face).
- Optional smooth shank bore occupies [-shank_len, 0] (radius R_shank + clearance),
  followed by the internal thread cavity in [-(shank_len + thread_height), -shank_len].
- When Shank Length == 0, the top entry ring closes flush at R_maj + clearance.
- Tail features sit at the -Z tip end (matching Bolt's tip):
  * Cap lid seals the -Z bottom in [-(body_h + cap_thickness), -body_h].
  * Lock nut crimped metal collar & separate Nylon insert ring sit at the -Z end.
  * 12-Point circular bearing flange sits at Z = 0 with bi-hex body extending along -Z.
- Clearance (surface-normal gap g) is applied symmetrically in Bolt_GN_Main:
  Bolt shrinks inward by -g, while Nut receives pre-expanded cavity diameters
  (shank +2g, flanks +2g / sin(flank_half_angle)) plus Cap Clearance +g on the
  Cap blind floor, keeping pitch, phase, and 1:1 welding invariant.
"""

import math
import bpy
from ..presets import DEFAULT_DEPTH_RUNOUT, DEFAULT_WIDTH_RUNOUT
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
    shank_len = b.in_socket("Shank Length", "NodeSocketFloat", default=0.0, min_val=0.0, subtype="DISTANCE")
    shank_dia = b.in_socket("Shank Diameter", "NodeSocketFloat", default=0.006, min_val=1e-6, subtype="DISTANCE")
    thread_height = b.in_socket("Thread Height", "NodeSocketFloat", default=0.005, min_val=1e-6, subtype="DISTANCE")
    cap_thickness = b.in_socket("Cap Thickness", "NodeSocketFloat", default=0.002, min_val=1e-6, subtype="DISTANCE")
    cap_clearance = b.in_socket("Cap Clearance", "NodeSocketFloat", default=0.0, min_val=0.0, subtype="DISTANCE")
    nut_sides = b.in_socket("Nut Sides", "NodeSocketInt", default=6, min_val=3, max_val=16)
    flange_dia = b.in_socket("Flange Diameter", "NodeSocketFloat", default=0.0105, min_val=1e-6, subtype="DISTANCE")
    major_dia = b.in_socket("Major Diameter", "NodeSocketFloat", default=0.006, min_val=1e-6, subtype="DISTANCE")
    minor_dia = b.in_socket("Minor Diameter", "NodeSocketFloat", default=0.004917, min_val=1e-6, subtype="DISTANCE")
    pitch = b.in_socket("Pitch", "NodeSocketFloat", default=0.001, min_val=1e-6, subtype="DISTANCE")
    crest_pct = b.in_socket("Crest Percent", "NodeSocketFloat", default=12.5, min_val=1.0, max_val=80.0)
    crest_chamfer = b.in_socket("Crest Chamfer", "NodeSocketFloat", default=0.0, min_val=0.0, max_val=1.0)
    root_pct = b.in_socket("Root Percent", "NodeSocketFloat", default=25.0, min_val=1.0, max_val=80.0)
    upper_flank_ratio = b.in_socket("Upper Flank Ratio", "NodeSocketFloat", default=0.5, min_val=0.05, max_val=0.95)
    z_shift = b.in_socket("Z Shift", "NodeSocketFloat", default=0.0, subtype="DISTANCE")
    depth_runout = b.in_socket("Depth Runout", "NodeSocketFloat", default=DEFAULT_DEPTH_RUNOUT, min_val=0.0, max_val=1.0)
    width_runout = b.in_socket("Width Runout", "NodeSocketFloat", default=DEFAULT_WIDTH_RUNOUT, min_val=0.0, max_val=1.0)
    end_thickness = b.in_socket("End Thickness", "NodeSocketFloat", default=0.00065, min_val=0.0001, subtype="DISTANCE")
    end_phase_offset = b.in_socket("End Phase Offset", "NodeSocketFloat", default=0.0, min_val=0.0, max_val=0.5)
    profile_span = b.in_socket("Profile Span", "NodeSocketFloat", default=0.0, min_val=0.0)

    out_geo = b.out_socket("Geometry", "NodeSocketGeometry")

    clr_normal = b.math("MAXIMUM", cap_clearance, 0.0)
    end_t = b.math("MAXIMUM", end_thickness, 1e-4)
    r_maj = b.math("MULTIPLY", major_dia, 0.5)
    r_min = b.math("MULTIPLY", minor_dia, 0.5)
    r_shank = b.math("MULTIPLY", shank_dia, 0.5)

    has_shank = b.cmp("GREATER_THAN", shank_len, 1e-6, "FLOAT")
    eff_shank_len = b.switch(has_shank, 0.0, shank_len, "FLOAT")
    r_top = r_shank
    r_cavity_max = b.math("MAXIMUM", r_maj, r_top)
    total_h = b.math("ADD", b.math("ADD", eff_shank_len, thread_height), end_t)

    half_flat = b.math("MAXIMUM", b.math("MULTIPLY", nut_size, 0.5), b.math("MULTIPLY", r_cavity_max, 1.15))

    # ------------------------------------------------------------------
    # Shared chamfer math for Hex & Lock nuts
    # ------------------------------------------------------------------
    bevel_r = b.math("MAXIMUM", b.math("SUBTRACT", half_flat, b.math("MULTIPLY", half_flat, 0.02)), b.math("MULTIPLY", r_cavity_max, 1.05))
    bevel_deg = b.math("MINIMUM", 45.0, b.math("MULTIPLY", 5.0, nut_sides))
    tan_bevel = b.math("TANGENT", b.math("RADIANS", bevel_deg))

    half_sec = b.math("DIVIDE", math.pi, nut_sides)
    r_corner = b.math("DIVIDE", half_flat, b.math("MAXIMUM", b.math("COSINE", half_sec), 0.1))
    z_bev_max = b.math("MULTIPLY", b.math("MAXIMUM", b.math("SUBTRACT", r_corner, bevel_r), 0.0), tan_bevel)
    eff_hex_h = b.math("MAXIMUM", total_h, b.math("MULTIPLY", z_bev_max, 2.4))
    hex_thread_h = b.math("SUBTRACT", b.math("SUBTRACT", eff_hex_h, eff_shank_len), end_t)
    z_hex_bot = b.math("MULTIPLY", eff_hex_h, -1.0)

    def _hex_rows(th):
        r_f = polygon_polar_radius(b, th, half_flat, nut_sides)
        dr = b.math("MAXIMUM", b.math("SUBTRACT", r_f, bevel_r), 0.0)
        z_bev = b.math("MULTIPLY", dr, tan_bevel)
        z_top_bev = b.math("MULTIPLY", z_bev, -1.0)
        z_bot_bev = b.math("ADD", z_hex_bot, z_bev)
        return [
            (r_top, 0.0),
            (bevel_r, 0.0),
            (r_f, z_top_bev),
            (r_f, z_bot_bev),
            (bevel_r, z_hex_bot),
            (r_maj, z_hex_bot),
        ]

    # ------------------------------------------------------------------
    # 0. HEX Nut outer body (connects (r_top, 0) -> outer -> (r_maj, -eff_hex_h))
    # ------------------------------------------------------------------
    hex_body = build_profile_revolve(b, ring_verts, _hex_rows)

    # ------------------------------------------------------------------
    # 1. LOCK Nut (Nyloc): Hex body in [-eff_hex_h, 0] + crimped collar & Nylon ring at -Z tip end
    # ------------------------------------------------------------------
    collar_h = b.math("MULTIPLY", bevel_r, 0.42)
    collar_r = b.math("MULTIPLY", bevel_r, 0.94)
    collar_rim_r = b.math("MAXIMUM", b.math("MULTIPLY", bevel_r, 0.74), b.math("MULTIPLY", r_maj, 1.08))
    collar_lip_h = b.math("MULTIPLY", collar_h, 0.22)
    z_col_bot = b.math("SUBTRACT", z_hex_bot, collar_h)
    z_col_mid = b.math("SUBTRACT", z_hex_bot, b.math("MULTIPLY", collar_h, 0.58))
    z_col_in = b.math("ADD", z_col_bot, collar_lip_h)

    # Metal shell goes continuously from entry (r_top, 0), down hex flats,
    # down collar outer curve, around crimped bottom lip, up inside collar wall, to (r_maj, z_hex_bot).
    def _lock_metal_rows(th):
        r_f = polygon_polar_radius(b, th, half_flat, nut_sides)
        dr = b.math("MAXIMUM", b.math("SUBTRACT", r_f, bevel_r), 0.0)
        z_bev = b.math("MULTIPLY", dr, tan_bevel)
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
            (r_maj, z_hex_bot),
        ]

    lock_body = build_profile_revolve(b, ring_verts, _lock_metal_rows)

    # Separate closed watertight pure-quad Nylon insert ring (inside -Z collar)
    nylon_r_out = b.math("MULTIPLY", collar_rim_r, 0.99)
    nylon_r_in = b.math("MULTIPLY", r_min, 0.98)
    nylon_z_top = b.math("SUBTRACT", z_hex_bot, b.math("MULTIPLY", collar_h, 0.04))
    nylon_z_bot = b.math("ADD", z_col_bot, b.math("MULTIPLY", collar_lip_h, 0.55))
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
    # 2. 12-POINT Nut (Circular bearing flange at Z=0 + bi-hex lower in [-p12_h, 0])
    # ------------------------------------------------------------------
    p12_half = b.math("MAXIMUM", b.math("MULTIPLY", nut_size, 0.38), b.math("MULTIPLY", r_cavity_max, 1.12))
    p12_bev_r = b.math("MULTIPLY", p12_half, 0.96)
    p12_flange_r = b.math("MAXIMUM", b.math("MULTIPLY", flange_dia, 0.5), b.math("MULTIPLY", p12_half, 1.25))
    p12_h = b.math("MAXIMUM", total_h, b.math("MULTIPLY", nut_size, 0.05))
    p12_thread_h = b.math("SUBTRACT", b.math("SUBTRACT", p12_h, eff_shank_len), end_t)
    p12_flange_h = b.math("MULTIPLY", p12_h, 0.24)
    p12_taper_z = b.math("MULTIPLY", p12_h, 0.36)
    p12_bev_z = b.math(
        "MINIMUM",
        b.math("MULTIPLY", p12_h, 0.03),
        b.math("MULTIPLY", b.math("SUBTRACT", p12_flange_r, r_cavity_max), 0.45),
    )
    p12_top_drop = b.math("MULTIPLY", p12_h, 0.08)

    z_p12_bot = b.math("MULTIPLY", p12_h, -1.0)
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
            (r_maj, z_p12_bot),
        ]

    p12_body = build_profile_revolve(b, ring_verts, _p12_rows)

    # ------------------------------------------------------------------
    # 3. CYLINDER Nut (Open-through round nut: bevel at Z=0 entry, fillet at -Z tip end)
    # ------------------------------------------------------------------
    wall_margin = b.math("SUBTRACT", half_flat, r_cavity_max)
    cyl_fillet_r = b.math("MINIMUM", b.math("MULTIPLY", half_flat, 0.12), b.math("MULTIPLY", total_h, 0.25))
    cyl_entry_bev = b.math("MINIMUM", b.math("MULTIPLY", total_h, 0.03), b.math("MULTIPLY", wall_margin, 0.45))
    cyl_h = b.math("MAXIMUM", total_h, b.math("MULTIPLY", cyl_fillet_r, 2.5))
    cyl_thread_h = b.math("SUBTRACT", b.math("SUBTRACT", cyl_h, eff_shank_len), end_t)
    cyl_top_r = b.math("SUBTRACT", half_flat, cyl_fillet_r)
    z_cyl_bot = b.math("MULTIPLY", cyl_h, -1.0)
    z_cyl_arc_center = b.math("ADD", z_cyl_bot, cyl_fillet_r)

    cyl_upper_rows = [
        (r_top, 0.0),
        (b.math("SUBTRACT", half_flat, cyl_entry_bev), 0.0),
        (half_flat, b.math("MULTIPLY", cyl_entry_bev, -1.0)),
    ]
    cyl_arc_rows = []
    for deg in (90.0, 67.5, 45.0, 22.5, 0.0):
        rad = math.radians(deg)
        r_pt = b.math("ADD", cyl_top_r, b.math("MULTIPLY", cyl_fillet_r, math.sin(rad)))
        z_pt = b.math("SUBTRACT", z_cyl_arc_center, b.math("MULTIPLY", cyl_fillet_r, math.cos(rad)))
        cyl_arc_rows.append((r_pt, z_pt))

    cyl_body = build_profile_revolve(b, ring_verts, cyl_upper_rows + cyl_arc_rows + [(r_maj, z_cyl_bot)])

    # ------------------------------------------------------------------
    # 4. CAP Nut (Closed-bottom cylindrical cap nut, pure-quad genus-0)
    #    Open entry at Z = 0; cavity spans [-(total_h + clearance), 0] so the blind
    #    floor also clears a same-spec Bolt tip by surface-normal gap g.
    # ------------------------------------------------------------------
    lid_t = b.math("MAXIMUM", cap_thickness, 1e-5)
    cap_int_h = b.math("ADD", total_h, clr_normal)
    cap_ext_h = b.math("ADD", cap_int_h, lid_t)
    cap_fillet_r = b.math("MINIMUM", b.math("MULTIPLY", half_flat, 0.12), b.math("MULTIPLY", cap_ext_h, 0.25))
    cap_entry_bev = b.math("MINIMUM", b.math("MULTIPLY", cap_ext_h, 0.03), b.math("MULTIPLY", wall_margin, 0.45))
    cap_top_r = b.math("SUBTRACT", half_flat, cap_fillet_r)
    z_cap_int_bot = b.math("MULTIPLY", cap_int_h, -1.0)
    z_cap_ext_bot = b.math("MULTIPLY", cap_ext_h, -1.0)
    z_cap_arc_center = b.math("ADD", z_cap_ext_bot, cap_fillet_r)

    cap_upper_rows = [
        (r_top, 0.0),
        (b.math("SUBTRACT", half_flat, cap_entry_bev), 0.0),
        (half_flat, b.math("MULTIPLY", cap_entry_bev, -1.0)),
    ]
    cap_arc_rows = []
    for deg in (90.0, 67.5, 45.0, 22.5, 0.0):
        rad = math.radians(deg)
        r_pt = b.math("ADD", cap_top_r, b.math("MULTIPLY", cap_fillet_r, math.sin(rad)))
        z_pt = b.math("SUBTRACT", z_cap_arc_center, b.math("MULTIPLY", cap_fillet_r, math.cos(rad)))
        cap_arc_rows.append((r_pt, z_pt))

    cap_outer_shell = build_profile_revolve(b, ring_verts, cap_upper_rows + cap_arc_rows)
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
            "Radius": r_maj,
            "Z": z_cap_int_bot,
            "Flip Normal": False,
        },
    ).outputs["Geometry"]
    cap_body = b.join(cap_outer_shell, cap_outer_disk, cap_inner_floor)

    # Select body & matching internal thread height
    nut_body = b.index_switch(nut_type_idx, [hex_body, lock_body, p12_body, cyl_body, cap_body], data_type="GEOMETRY")
    thread_h = b.index_switch(nut_type_idx, [hex_thread_h, hex_thread_h, p12_thread_h, cyl_thread_h, thread_height], data_type="FLOAT")
    end_clr = b.index_switch(nut_type_idx, [0.0, 0.0, 0.0, 0.0, clr_normal], data_type="FLOAT")
    nylon_out = b.index_switch(nut_type_idx, [empty_geo, nylon_ring, empty_geo, empty_geo, empty_geo], data_type="GEOMETRY")

    int_thread = b.group(
        internal_thread_tree,
        **{
            "Ring Verts": ring_verts,
            "Shank Length": eff_shank_len,
            "Shank Diameter": shank_dia,
            "Height": thread_h,
            "End Clearance": end_clr,
            "Major Diameter": major_dia,
            "Minor Diameter": minor_dia,
            "Pitch": pitch,
            "Crest Percent": crest_pct,
            "Crest Chamfer": crest_chamfer,
            "Root Percent": root_pct,
            "Upper Flank Ratio": upper_flank_ratio,
            "Z Shift": z_shift,
            "Depth Runout": depth_runout,
            "Width Runout": width_runout,
            "End Thickness": end_t,
            "End Phase Offset": end_phase_offset,
            "Profile Span": profile_span,
        },
    ).outputs["Geometry"]

    metal_joined = b.join(nut_body, int_thread)
    merge_dist = b.math("MULTIPLY", b.math("MINIMUM", pitch, nut_size), 1e-4)
    metal_welded = b.merge(metal_joined, merge_dist)
    nylon_welded = b.merge(nylon_out, merge_dist)

    b.link(b.join(metal_welded, nylon_welded), out_geo)
    return tree
