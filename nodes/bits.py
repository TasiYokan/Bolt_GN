# SPDX-License-Identifier: GPL-3.0-or-later
"""Pure-quad drive bit recess generators (all 10 types + Security Pin).

Supported Bit Types (Bit Type Index):
  0: None           (flat pure-quad top cap)
  1: Allen          (6-sided hex)
  2: Torx           (6-lobe hexalobular ISO 10664)
  3: Phillips       (4-wing tapered cross)
  4: Robertson      (4-sided square)
  5: N-Sided        (variable N-sided polygon)
  6: Star           (6-point hexagram)
  7: Double Square  (8-point octagram)
  8: Double Hex     (12-point dodecagram)
  9: XZN            (12-point triple-square)
 10: 12-Spline      (12-point spline)

Topology contract:
- Outer ring has `ring_verts` vertices at radius `hole_radius`, Z = top_z,
  matching the bolt head's top inner opening 1:1.
- Recess bottom is closed by a pure-quad star-domain cap (or a central
  security pin cylinder + circular pure-quad pin cap when Security Pin is enabled).
"""

import math
import bpy
from .builder import NodeBuilder
from .quad_cap import build_quad_cap_fields
from .heads import polygon_polar_radius


def _star_polar_radius(b: NodeBuilder, theta, r_out, n_points, inner_ratio):
    """Exact polar radius of an N-pointed star polygon connecting outer tip (r_out)
    at sector center to inner valley (r_out * inner_ratio) at half-sector boundary.
    """
    sector = b.math("DIVIDE", 2.0 * math.pi, n_points)
    half_sec = b.math("DIVIDE", math.pi, n_points)
    shifted = b.math("ADD", theta, half_sec)
    local = b.math("SUBTRACT", b.math("FLOORED_MODULO", shifted, sector), half_sec)
    alpha = b.math("ABSOLUTE", local)  # in [0, half_sec]

    r_in = b.math("MULTIPLY", r_out, inner_ratio)
    sin_hs = b.math("SINE", half_sec)
    num = b.math("MULTIPLY", b.math("MULTIPLY", r_out, r_in), sin_hs)
    den = b.math(
        "ADD",
        b.math("MULTIPLY", r_in, b.math("SINE", b.math("SUBTRACT", half_sec, alpha))),
        b.math("MULTIPLY", r_out, b.math("SINE", alpha)),
    )
    return b.math("DIVIDE", num, b.math("MAXIMUM", den, 1e-6))


def _torx_polar_radius(b: NodeBuilder, theta, r_out):
    """Smooth 6-lobe hexalobular ISO 10664 profile with outer radius = r_out."""
    c6 = b.math("COSINE", b.math("MULTIPLY", theta, 6.0))
    c12 = b.math("COSINE", b.math("MULTIPLY", theta, 12.0))
    factor = b.math(
        "ADD",
        0.845,
        b.math("ADD", b.math("MULTIPLY", 0.140, c6), b.math("MULTIPLY", 0.015, c12)),
    )
    return b.math("MULTIPLY", r_out, factor)


def _phillips_polar_radius(b: NodeBuilder, theta, r_out):
    """Exact 4-wing Phillips cross contour with blade half-width w = 0.275 * r_out."""
    sector = math.pi * 0.5
    half_sec = math.pi * 0.25
    shifted = b.math("ADD", theta, half_sec)
    local = b.math("SUBTRACT", b.math("FLOORED_MODULO", shifted, sector), half_sec)
    alpha = b.math("ABSOLUTE", local)  # in [0, pi/4]

    w = b.math("MULTIPLY", r_out, 0.275)
    r_tip = b.math("DIVIDE", r_out, b.math("MAXIMUM", b.math("COSINE", alpha), 1e-4))
    r_flank = b.math("DIVIDE", w, b.math("MAXIMUM", b.math("SINE", alpha), 1e-4))
    return b.math("MINIMUM", r_tip, r_flank)


def create_bit_profile_group(
    name: str = "Bolt_GN_BitProfile",
) -> bpy.types.GeometryNodeTree:
    """Shared polar radius evaluator for all drive bit profiles.

    Evaluates (R Top, R Bot) for a given `Theta` and `Bit Type Index`, allowing
    the recess wall, bottom cap, and security-pin wall to share one compact profile graph.
    """
    tree = bpy.data.node_groups.get(name)
    if tree is None:
        tree = bpy.data.node_groups.new(name, "GeometryNodeTree")

    b = NodeBuilder(tree)

    bit_type_idx = b.in_socket("Bit Type Index", "NodeSocketInt", default=1, min_val=0)
    theta = b.in_socket("Theta", "NodeSocketFloat", default=0.0)
    poly_half = b.in_socket("Poly Half", "NodeSocketFloat", default=0.002, min_val=1e-6)
    poly_sides = b.in_socket("Poly Sides", "NodeSocketInt", default=6, min_val=3)
    torx_r = b.in_socket("Torx R", "NodeSocketFloat", default=0.002, min_val=1e-6)
    phil_r = b.in_socket("Phil R", "NodeSocketFloat", default=0.002, min_val=1e-6)
    star_r = b.in_socket("Star R", "NodeSocketFloat", default=0.002, min_val=1e-6)
    star_pts = b.in_socket("Star Points", "NodeSocketInt", default=6, min_val=3)
    star_ratio = b.in_socket("Star Inner Ratio", "NodeSocketFloat", default=0.577, min_val=0.01)

    out_r_top = b.out_socket("R Top", "NodeSocketFloat")
    out_r_bot = b.out_socket("R Bot", "NodeSocketFloat")

    r_poly = polygon_polar_radius(b, theta, poly_half, poly_sides)
    r_torx = _torx_polar_radius(b, theta, torx_r)
    r_phil = _phillips_polar_radius(b, theta, phil_r)
    r_star = _star_polar_radius(b, theta, star_r, star_pts, star_ratio)

    r_top = b.index_switch(
        bit_type_idx,
        [r_poly, r_poly, r_torx, r_phil, r_poly, r_poly, r_star, r_star, r_star, r_star, r_star],
        data_type="FLOAT",
    )
    # Phillips tapers linearly to 0.55 * r_top at the bottom; all other profiles are straight-walled
    is_phillips = b.cmp("EQUAL", bit_type_idx, 3, "INT")
    r_bot = b.switch(is_phillips, r_top, b.math("MULTIPLY", r_top, 0.55), "FLOAT")

    b.link(r_top, out_r_top)
    b.link(r_bot, out_r_bot)
    return tree


def create_bits_group(
    quad_cap_tree: bpy.types.GeometryNodeTree,
    bit_profile_tree: bpy.types.GeometryNodeTree,
    name: str = "Bolt_GN_Bits",
) -> bpy.types.GeometryNodeTree:
    """Create the drive bit sub-node-group outputting (Geometry, Hole Radius)."""
    tree = bpy.data.node_groups.get(name)
    if tree is None:
        tree = bpy.data.node_groups.new(name, "GeometryNodeTree")

    b = NodeBuilder(tree)

    bit_type_idx = b.in_socket("Bit Type Index", "NodeSocketInt", default=0, min_val=0)
    ring_verts = b.in_socket("Ring Verts", "NodeSocketInt", default=36, min_val=12)
    top_z = b.in_socket("Top Z", "NodeSocketFloat", default=0.0, subtype="DISTANCE")
    bit_size = b.in_socket("Bit Size", "NodeSocketFloat", default=0.005, min_val=1e-6, subtype="DISTANCE")
    bit_depth = b.in_socket("Bit Depth", "NodeSocketFloat", default=0.003, min_val=1e-6, subtype="DISTANCE")
    bit_sides = b.in_socket("Bit Sides", "NodeSocketInt", default=6, min_val=3, max_val=16)
    security_pin = b.in_socket("Security Pin", "NodeSocketBool", default=False)
    max_hole_r = b.in_socket("Max Hole Radius", "NodeSocketFloat", default=0.004, min_val=1e-6, subtype="DISTANCE")

    out_geo = b.out_socket("Geometry", "NodeSocketGeometry")
    out_hole_r = b.out_socket("Hole Radius", "NodeSocketFloat")

    safe_depth = b.math("MAXIMUM", bit_depth, b.math("MULTIPLY", max_hole_r, 0.02))
    max_outer_r = b.math("DIVIDE", max_hole_r, 1.06)
    half_bit = b.math("MULTIPLY", bit_size, 0.5)

    # ------------------------------------------------------------------
    # Unified per-type scalar sizing (evaluated once per bit type)
    # ------------------------------------------------------------------
    # 0. None
    none_hole_r = b.math("MULTIPLY", max_hole_r, 0.45)

    # 1 (Allen=6), 4 (Robertson=4), 5 (N-Sided=bit_sides)
    poly_sides = b.index_switch(
        bit_type_idx,
        [6, 6, 6, 6, 4, bit_sides, 6, 6, 6, 6, 6],
        data_type="INT",
    )
    poly_cos_h = b.math("MAXIMUM", b.math("COSINE", b.math("DIVIDE", math.pi, poly_sides)), 0.1)
    poly_circ = b.math("DIVIDE", half_bit, poly_cos_h)
    poly_sc = b.math("MINIMUM", 1.0, b.math("DIVIDE", max_outer_r, b.math("MAXIMUM", poly_circ, 1e-6)))
    poly_half_c = b.math("MULTIPLY", half_bit, poly_sc)
    poly_hole_r = b.math("MULTIPLY", b.math("MULTIPLY", poly_circ, poly_sc), 1.06)
    poly_pin_r = b.math("MULTIPLY", poly_half_c, 0.35)

    # 2. Torx
    torx_r_out = b.math("MINIMUM", half_bit, max_outer_r)
    torx_hole_r = b.math("MULTIPLY", torx_r_out, 1.06)
    torx_pin_r = b.math("MULTIPLY", torx_r_out, 0.30)

    # 3. Phillips (corner sits at sqrt(1 + 0.275^2) * r_out = 1.0371 * r_out)
    phil_r_out = b.math("MINIMUM", half_bit, b.math("DIVIDE", max_outer_r, 1.04))
    phil_hole_r = b.math("MULTIPLY", phil_r_out, 1.10)

    # 6..10. Star / Polygram family (matching BoltFactory turning angles)
    star_ratio_6 = math.cos(math.radians(60.0)) / math.cos(math.radians(30.0))
    star_ratio_8 = math.cos(math.radians(45.0)) / math.cos(math.radians(22.5))
    star_ratio_12_dhex = math.cos(math.radians(30.0)) / math.cos(math.radians(15.0))
    star_ratio_12_xzn = math.cos(math.radians(45.0)) / math.cos(math.radians(30.0))
    star_ratio_12_spl = math.cos(math.radians(60.0)) / math.cos(math.radians(45.0))

    star_pts = b.index_switch(
        bit_type_idx,
        [6, 6, 6, 6, 6, 6, 6, 8, 12, 12, 12],
        data_type="INT",
    )
    star_ratio = b.index_switch(
        bit_type_idx,
        [
            star_ratio_6,
            star_ratio_6,
            star_ratio_6,
            star_ratio_6,
            star_ratio_6,
            star_ratio_6,
            star_ratio_6,
            star_ratio_8,
            star_ratio_12_dhex,
            star_ratio_12_xzn,
            star_ratio_12_spl,
        ],
        data_type="FLOAT",
    )
    star_r_out = b.math("MINIMUM", half_bit, max_outer_r)
    star_hole_r = b.math("MULTIPLY", star_r_out, 1.06)
    star_pin_r = b.math("MULTIPLY", b.math("MULTIPLY", star_r_out, star_ratio), 0.40)

    hole_radius = b.index_switch(
        bit_type_idx,
        [
            none_hole_r,
            poly_hole_r,
            torx_hole_r,
            phil_hole_r,
            poly_hole_r,
            poly_hole_r,
            star_hole_r,
            star_hole_r,
            star_hole_r,
            star_hole_r,
            star_hole_r,
        ],
        data_type="FLOAT",
    )
    pin_radius = b.index_switch(
        bit_type_idx,
        [
            0.0,
            poly_pin_r,
            torx_pin_r,
            0.0,
            poly_pin_r,
            poly_pin_r,
            star_pin_r,
            star_pin_r,
            star_pin_r,
            star_pin_r,
            star_pin_r,
        ],
        data_type="FLOAT",
    )

    def _eval_profile(theta_sock):
        node = b.group(
            bit_profile_tree,
            **{
                "Bit Type Index": bit_type_idx,
                "Theta": theta_sock,
                "Poly Half": poly_half_c,
                "Poly Sides": poly_sides,
                "Torx R": torx_r_out,
                "Phil R": phil_r_out,
                "Star R": star_r_out,
                "Star Points": star_pts,
                "Star Inner Ratio": star_ratio,
            },
        )
        return node.outputs["R Top"], node.outputs["R Bot"]

    # ------------------------------------------------------------------
    # Single shared recess topology (Standard + Security Pin variants)
    # ------------------------------------------------------------------
    z_bot = b.math("SUBTRACT", top_z, safe_depth)
    vx = b.imath("ADD", ring_verts, 1)
    dtheta = b.math("DIVIDE", 2.0 * math.pi, ring_verts)

    # Standard (no security pin): 3-row wall + star-domain bottom QuadCap
    grid_std = b.grid(1.0, 1.0, vx, 3)
    idx_s = b.index()
    row_s = b.imath("FLOORED_MODULO", idx_s, 3)
    col_s = b.imath("DIVIDE_FLOOR", idx_s, 3)
    th_s = b.math("MULTIPLY", col_s, dtheta)
    r_top_s, r_bot_s = _eval_profile(th_s)

    r_val_s = b.index_switch(row_s, [r_bot_s, r_top_s, hole_radius], "FLOAT")
    z_val_s = b.index_switch(row_s, [z_bot, top_z, top_z], "FLOAT")
    wall_std = b.set_pos(
        grid_std,
        pos=b.combine_xyz(
            b.math("MULTIPLY", r_val_s, b.math("SINE", th_s)),
            b.math("MULTIPLY", r_val_s, b.math("COSINE", th_s)),
            z_val_s,
        ),
    )

    cap_grid, cap_r_inf, cap_theta = build_quad_cap_fields(b, ring_verts)
    _, cap_r_bot = _eval_profile(cap_theta)
    cap_r = b.math("MULTIPLY", cap_r_inf, cap_r_bot)
    cap_std = b.set_pos(
        cap_grid,
        pos=b.combine_xyz(
            b.math("MULTIPLY", cap_r, b.math("SINE", cap_theta)),
            b.math("MULTIPLY", cap_r, b.math("COSINE", cap_theta)),
            z_bot,
        ),
    )
    geo_std = b.join(wall_std, cap_std)

    # Security Pin variant: 5-row wall + circular pin QuadCap (not enabled on Phillips)
    z_pin_top = b.math("SUBTRACT", top_z, b.math("MULTIPLY", safe_depth, 0.15))
    grid_pin = b.grid(1.0, 1.0, vx, 5)
    idx_p = b.index()
    row_p = b.imath("FLOORED_MODULO", idx_p, 5)
    col_p = b.imath("DIVIDE_FLOOR", idx_p, 5)
    th_p = b.math("MULTIPLY", col_p, dtheta)
    r_top_p, r_bot_p = _eval_profile(th_p)

    r_val_p = b.index_switch(row_p, [pin_radius, pin_radius, r_bot_p, r_top_p, hole_radius], "FLOAT")
    z_val_p = b.index_switch(row_p, [z_pin_top, z_bot, z_bot, top_z, top_z], "FLOAT")
    wall_pin = b.set_pos(
        grid_pin,
        pos=b.combine_xyz(
            b.math("MULTIPLY", r_val_p, b.math("SINE", th_p)),
            b.math("MULTIPLY", r_val_p, b.math("COSINE", th_p)),
            z_val_p,
        ),
    )
    cap_pin = b.group(
        quad_cap_tree,
        **{
            "Ring Verts": ring_verts,
            "Radius": pin_radius,
            "Z": z_pin_top,
            "Flip Normal": False,
        },
    ).outputs["Geometry"]
    geo_pin = b.join(wall_pin, cap_pin)

    use_pin = b.bmath("AND", security_pin, b.cmp("NOT_EQUAL", bit_type_idx, 3, "INT"))
    recess_geo = b.switch(use_pin, geo_std, geo_pin, "GEOMETRY")

    # 0. None (solid circular pure-quad top cap)
    none_geo = b.group(
        quad_cap_tree,
        **{
            "Ring Verts": ring_verts,
            "Radius": none_hole_r,
            "Z": top_z,
            "Flip Normal": False,
        },
    ).outputs["Geometry"]

    is_none = b.cmp("EQUAL", bit_type_idx, 0, "INT")
    out_g = b.switch(is_none, recess_geo, none_geo, "GEOMETRY")

    b.link(out_g, out_geo)
    b.link(hole_radius, out_hole_r)
    return tree
