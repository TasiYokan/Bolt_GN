# SPDX-License-Identifier: GPL-3.0-or-later
"""Pure-quad external & internal helical thread generators with true helical edge flow.

Topology invariants:
- External Thread:
  * Bearing plane (top of shank / underside of head) is at Z = 0.
  * Top ring has `ring_verts` vertices at radius R_shank.
  * Bottom tip has an ISO chamfer tapering smoothly to a pure-quad disk cap.
- Internal Thread:
  * Spans Z = 0 (top bearing/entry plane) down to Z = -(shank_len + height),
    matching External Thread's -Z growth direction and optional shank section.
  * Top flat ring at Z = 0 connects at R_shank (when Shank Length > 0) or R_maj
    (when Shank Length == 0); bottom flat ring terminates flush at R_maj.
- Four base rows expand to six only along the active tooth. The end bridges
  always see the original four rows and a separate circular support loop.
"""

import math
import bpy
from ..presets import (
    DEFAULT_DEPTH_RUNOUT,
    DEFAULT_WIDTH_RUNOUT,
    MIN_RUNOUT_TURNS,
    THREAD_TRANS_MARGIN,
)
from .builder import NodeBuilder

# Fixed compression ratio for non-threaded top/bottom boundary transition strips.
THREAD_END_SCALE = 0.20
# Fixed top transition allocation (in pitches): gap (0.13*P) + compressed pitch (0.06*P) = 0.19*P.
# Shared identically by External and Internal threads so Z phase locks at z_top_flat - 0.19*P
# with headroom (+/- 0.10*P) for exact 2D profile-offset Z shifts.
THREAD_TOP_GAP_FACTOR = 0.13
THREAD_TOP_PITCH_FACTOR = 0.06
THREAD_Z_SHIFT_MAX_FACTOR = 0.10


def compute_profile_normal_clearance(
    b: NodeBuilder,
    clearance,
    major_dia,
    minor_dia,
    pitch,
    crest_pct,
    root_pct,
    upper_flank_ratio=0.5,
):
    """Exact 2D profile normal offset for Bolt (inward -g) and Nut (outward +g).

    Each of the 4 profile edges (crest, root, upper flank, lower flank) offsets along
    its exact surface normal by g:
      - All radii (shank, major, minor) shift uniformly by +/- g
        (diameter +/- 2g), keeping entry/runout slopes 100% parallel between Bolt & Nut.
      - Upper/lower flank slopes remain strictly unchanged; vertex axial shifts are
        d_u = g * (L_u - dz_u) / dr and d_l = g * (L_l - dz_l) / dr, absorbed into
        crest/root flat widths and a global Z shift (+/- d_u) so z0 stays anchored at 0.
      - If g exceeds the flat-width budget (e.g. very large 3D-printing clearance on
        a tiny M3/M6 bolt crest), the excess g_rem seamlessly continues via the exact
        2x2 radial/axial flank-normal solution without self-intersection.
    """
    clr_normal = b.math("MAXIMUM", clearance, 0.0)
    crest_frac = b.clamp(b.math("DIVIDE", crest_pct, 100.0), 0.01, 0.85)
    root_frac = b.clamp(b.math("DIVIDE", root_pct, 100.0), 0.01, 0.85)
    flank_total = b.math("MAXIMUM", b.math("SUBTRACT", 1.0, b.math("ADD", crest_frac, root_frac)), 0.02)
    u_ratio = b.clamp(upper_flank_ratio, 0.05, 0.95)
    upper_frac = b.math("MULTIPLY", flank_total, u_ratio)
    lower_frac = b.math("MULTIPLY", flank_total, b.math("SUBTRACT", 1.0, u_ratio))

    p_safe = b.math("MAXIMUM", pitch, 1e-5)
    dr = b.math("MAXIMUM", b.math("MULTIPLY", b.math("SUBTRACT", major_dia, minor_dia), 0.5), 1e-7)
    dz_u = b.math("MAXIMUM", b.math("MULTIPLY", p_safe, upper_frac), 1e-7)
    dz_l = b.math("MAXIMUM", b.math("MULTIPLY", p_safe, lower_frac), 1e-7)
    dz_sum = b.math("ADD", dz_u, dz_l)

    dr2 = b.math("MULTIPLY", dr, dr)
    len_u = b.math("SQRT", b.math("ADD", dr2, b.math("MULTIPLY", dz_u, dz_u)))
    len_l = b.math("SQRT", b.math("ADD", dr2, b.math("MULTIPLY", dz_l, dz_l)))

    # Per-unit-g axial shifts for true 2D profile offset: d = g * (L - dz) / dr in (0, g)
    du_per_g = b.math("DIVIDE", b.math("SUBTRACT", len_u, dz_u), dr)
    dl_per_g = b.math("DIVIDE", b.math("SUBTRACT", len_l, dz_l), dr)
    dw_frac_per_g = b.math("MAXIMUM", b.math("DIVIDE", b.math("ADD", du_per_g, dl_per_g), p_safe), 1e-7)

    # Overflow continuation factors when g exceeds flat-width budget
    dr_rem_factor = b.clamp(b.math("DIVIDE", b.math("ADD", len_l, len_u), dz_sum), 1.0, 8.0)
    dz_rem_num = b.math("SUBTRACT", b.math("MULTIPLY", len_u, dz_l), b.math("MULTIPLY", len_l, dz_u))
    dz_rem_factor = b.clamp(b.math("DIVIDE", dz_rem_num, b.math("MULTIPLY", dr, dz_sum)), -1.5, 1.5)

    def _profile_span_from_fracs(crest_f, root_f):
        c_ext = b.math("MULTIPLY", crest_f, 0.5)
        z2_f = b.math("ADD", crest_f, lower_frac)
        z3_f = b.math("ADD", z2_f, root_f)
        c_int = b.mix(0.5, z2_f, z3_f)
        half_r = b.math("MULTIPLY", root_f, 0.5)
        t_ext = b.math("MAXIMUM", c_int, b.math("ADD", upper_frac, c_ext))
        b_ext = b.math("MAXIMUM", b.math("ADD", lower_frac, c_ext), b.math("ADD", upper_frac, half_r))
        return b.math("ADD", t_ext, b_ext)

    def _side_params(width_budget_frac, sign: float):
        # Preserve at least 1.5% flat width to prevent crest/root inversion
        max_dw = b.math("MULTIPLY", b.math("MAXIMUM", b.math("SUBTRACT", width_budget_frac, 0.015), 0.0), 0.90)
        g_iso = b.math("MINIMUM", clr_normal, b.math("DIVIDE", max_dw, dw_frac_per_g))
        g_rem = b.math("MAXIMUM", b.math("SUBTRACT", clr_normal, g_iso), 0.0)

        dw_frac = b.math("MULTIPLY", g_iso, dw_frac_per_g)
        if sign > 0.0:
            eff_crest_f = b.math("ADD", crest_frac, dw_frac)
            eff_root_f = b.math("SUBTRACT", root_frac, dw_frac)
        else:
            eff_crest_f = b.math("SUBTRACT", crest_frac, dw_frac)
            eff_root_f = b.math("ADD", root_frac, dw_frac)

        eff_crest_p = b.math("MULTIPLY", eff_crest_f, 100.0)
        eff_root_p = b.math("MULTIPLY", eff_root_f, 100.0)
        side_span = _profile_span_from_fracs(eff_crest_f, eff_root_f)

        r_delta = b.math("ADD", g_iso, b.math("MULTIPLY", g_rem, dr_rem_factor))
        dia_delta = b.math("MULTIPLY", r_delta, 2.0)

        z_sh_mag = b.math("ADD", b.math("MULTIPLY", g_iso, du_per_g), b.math("MULTIPLY", g_rem, dz_rem_factor))
        z_sh = z_sh_mag if sign > 0.0 else b.math("MULTIPLY", z_sh_mag, -1.0)
        return dia_delta, z_sh, eff_crest_p, eff_root_p, side_span

    shank_clr_dia = b.math("MULTIPLY", clr_normal, 2.0)
    bolt_dia_d, bolt_z_sh, bolt_crest_p, bolt_root_p, bolt_span = _side_params(crest_frac, sign=-1.0)
    nut_dia_d, nut_z_sh, nut_crest_p, nut_root_p, nut_span = _side_params(root_frac, sign=+1.0)
    shared_profile_span = b.math("MAXIMUM", bolt_span, nut_span)
    bolt_params = (bolt_dia_d, bolt_z_sh, bolt_crest_p, bolt_root_p)
    nut_params = (nut_dia_d, nut_z_sh, nut_crest_p, nut_root_p)
    return clr_normal, shank_clr_dia, shared_profile_span, bolt_params, nut_params


def _cyl_pos(b: NodeBuilder, radius, theta, z):
    """Map cylindrical (radius, theta, z) to Bolt_GN (R*sin(theta), R*cos(theta), z)."""
    x = b.math("MULTIPLY", radius, b.math("SINE", theta))
    y = b.math("MULTIPLY", radius, b.math("COSINE", theta))
    return b.combine_xyz(x, y, z)


def _xy_at(b: NodeBuilder, radius, theta):
    """Precompute cylindrical (x, y) once for a shared theta column."""
    return (
        b.math("MULTIPLY", radius, b.math("SINE", theta)),
        b.math("MULTIPLY", radius, b.math("COSINE", theta)),
    )


def _quad_from_pts(b: NodeBuilder, p_tl, p_bl, p_br, p_tr):
    """Build a single outward-facing quad from 4 precomputed 3D corner vectors.

    MeshGrid(2, 2) face order is [0, 2, 3, 1], so:
      idx 0 -> TL, idx 1 -> BL, idx 2 -> TR, idx 3 -> BR
    gives normal (+theta) x (-z) = outward.
    """
    g = b.grid(1.0, 1.0, 2, 2)
    pos = b.index_switch(b.index(), [p_tl, p_bl, p_tr, p_br], data_type="VECTOR")
    return b.set_pos(g, pos=pos)


def _bridge_interior(b, x, y, upper, lower):
    # Keep both poles strictly inside their quads, not on the diagonals.
    return (b.combine_xyz(x, y, b.mix(0.2, upper, lower)),
            b.combine_xyz(x, y, b.mix(0.8, upper, lower)))


def _build_1_to_5_bridge(
    b: NodeBuilder,
    r,
    t0,
    t1,
    t2,
    z_top_0,
    z_top_1,
    z_bot_0,
    z_bot_1,
    z_right_pts,
):
    """10-quad strictly convex bridge from Left (1 edge) to Right (5 edges)."""
    zr0, zr1, zr2, zr3, zr4, zr5 = z_right_pts

    # Keep internal bridge vertices strictly coplanar with the surrounding faceted cylinder quads
    x0, y0 = _xy_at(b, r, t0)
    x1, y1 = _xy_at(b, r, t1)
    x2, y2 = _xy_at(b, r, t2)
    x01, y01 = b.mix(0.5, x0, x1), b.mix(0.5, y0, y1)
    x12, y12 = b.mix(0.5, x1, x2), b.mix(0.5, y1, y2)

    L0 = b.combine_xyz(x0, y0, z_top_0)
    L1 = b.combine_xyz(x0, y0, z_bot_0)

    zm0 = z_top_1
    zm3 = z_bot_1
    zm1 = b.mix(1.0 / 3.0, zm0, zm3)
    zm2 = b.mix(2.0 / 3.0, zm0, zm3)
    M0 = b.combine_xyz(x1, y1, zm0)
    M1 = b.combine_xyz(x1, y1, zm1)
    M2 = b.combine_xyz(x1, y1, zm2)
    M3 = b.combine_xyz(x1, y1, zm3)

    P1 = b.combine_xyz(x01, y01, b.mix(1.0 / 3.0, z_top_0, z_bot_0))
    P2 = b.combine_xyz(x01, y01, b.mix(2.0 / 3.0, z_top_0, z_bot_0))

    R0 = b.combine_xyz(x2, y2, zr0)
    R1 = b.combine_xyz(x2, y2, zr1)
    R2 = b.combine_xyz(x2, y2, zr2)
    R3 = b.combine_xyz(x2, y2, zr3)
    R4 = b.combine_xyz(x2, y2, zr4)
    R5 = b.combine_xyz(x2, y2, zr5)

    Q1, Q2 = _bridge_interior(b, x12, y12, b.mix(0.5, zm1, zr2), b.mix(0.5, zm2, zr3))

    return b.join(
        _quad_from_pts(b, L0, P1, M1, M0),
        _quad_from_pts(b, L0, L1, P2, P1),
        _quad_from_pts(b, P1, P2, M2, M1),
        _quad_from_pts(b, P2, L1, M3, M2),
        _quad_from_pts(b, M0, M1, R1, R0),
        _quad_from_pts(b, M1, Q1, R2, R1),
        _quad_from_pts(b, M1, M2, Q2, Q1),
        _quad_from_pts(b, Q1, Q2, R3, R2),
        _quad_from_pts(b, Q2, M2, R4, R3),
        _quad_from_pts(b, M2, M3, R5, R4),
    )


def _build_5_to_1_bridge(
    b: NodeBuilder,
    r,
    t0,
    t1,
    t2,
    z_left_pts,
    z_top_1,
    z_top_2,
    z_bot_1,
    z_bot_2,
):
    """Mirror of _build_1_to_5_bridge: Left (5 edges) to Right (1 edge)."""
    zl0, zl1, zl2, zl3, zl4, zl5 = z_left_pts

    # Keep internal bridge vertices strictly coplanar with the surrounding faceted cylinder quads
    x0, y0 = _xy_at(b, r, t0)
    x1, y1 = _xy_at(b, r, t1)
    x2, y2 = _xy_at(b, r, t2)
    x01, y01 = b.mix(0.5, x0, x1), b.mix(0.5, y0, y1)
    x12, y12 = b.mix(0.5, x1, x2), b.mix(0.5, y1, y2)

    L0 = b.combine_xyz(x0, y0, zl0)
    L1 = b.combine_xyz(x0, y0, zl1)
    L2 = b.combine_xyz(x0, y0, zl2)
    L3 = b.combine_xyz(x0, y0, zl3)
    L4 = b.combine_xyz(x0, y0, zl4)
    L5 = b.combine_xyz(x0, y0, zl5)

    zm0 = z_top_1
    zm3 = z_bot_1
    zm1 = b.mix(1.0 / 3.0, zm0, zm3)
    zm2 = b.mix(2.0 / 3.0, zm0, zm3)
    M0 = b.combine_xyz(x1, y1, zm0)
    M1 = b.combine_xyz(x1, y1, zm1)
    M2 = b.combine_xyz(x1, y1, zm2)
    M3 = b.combine_xyz(x1, y1, zm3)

    R0 = b.combine_xyz(x2, y2, z_top_2)
    R1 = b.combine_xyz(x2, y2, z_bot_2)

    Q1, Q2 = _bridge_interior(b, x01, y01, b.mix(0.5, zl2, zm1), b.mix(0.5, zl3, zm2))

    P1 = b.combine_xyz(x12, y12, b.mix(1.0 / 3.0, z_top_2, z_bot_2))
    P2 = b.combine_xyz(x12, y12, b.mix(2.0 / 3.0, z_top_2, z_bot_2))

    return b.join(
        _quad_from_pts(b, L0, L1, M1, M0),
        _quad_from_pts(b, L1, L2, Q1, M1),
        _quad_from_pts(b, L2, L3, Q2, Q1),
        _quad_from_pts(b, Q1, Q2, M2, M1),
        _quad_from_pts(b, L3, L4, M2, Q2),
        _quad_from_pts(b, L4, L5, M3, M2),
        _quad_from_pts(b, M0, M1, P1, R0),
        _quad_from_pts(b, M1, M2, P2, P1),
        _quad_from_pts(b, P1, P2, R1, R0),
        _quad_from_pts(b, M2, M3, R1, P2),
    )


def create_thread_top_transition_group(
    name: str = "Bolt_GN_ThreadTopTransition",
) -> bpy.types.GeometryNodeTree:
    """Shared node group bridging flat N-vertex ring at z_top_flat down to helix top boundary (N + 4)."""
    tree = bpy.data.node_groups.get(name)
    if tree is None:
        tree = bpy.data.node_groups.new(name, "GeometryNodeTree")

    b = NodeBuilder(tree)
    ring_verts = b.in_socket("Ring Verts", "NodeSocketInt", default=36, min_val=12)
    r_top = b.in_socket("Radius", "NodeSocketFloat", default=0.003, min_val=1e-6)
    z_top_flat = b.in_socket("Z Top Flat", "NodeSocketFloat", default=0.0)
    z_h = b.in_socket("Z Helix", "NodeSocketFloat", default=0.0)
    pitch = b.in_socket("Pitch", "NodeSocketFloat", default=0.0002, min_val=1e-6)
    zsub1 = b.in_socket("Z Sub 1", "NodeSocketFloat", default=0.0)
    zsub2 = b.in_socket("Z Sub 2", "NodeSocketFloat", default=0.0)
    zsub3 = b.in_socket("Z Sub 3", "NodeSocketFloat", default=0.0)
    out_geo = b.out_socket("Geometry", "NodeSocketGeometry")

    dtheta = b.math("DIVIDE", 2.0 * math.pi, ring_verts)
    vx_reg = b.imath("SUBTRACT", ring_verts, 1)

    top_reg_grid = b.grid(1.0, 1.0, vx_reg, 2)
    tr_idx = b.index()
    tr_row = b.imath("FLOORED_MODULO", tr_idx, 2)
    tr_col = b.imath("DIVIDE_FLOOR", tr_idx, 2)
    tr_theta = b.math("MULTIPLY", tr_col, dtheta)
    tr_z_bot = b.math("SUBTRACT", z_h, b.math("MULTIPLY", b.math("DIVIDE", tr_col, ring_verts), pitch))
    tr_z = b.switch(b.cmp("EQUAL", tr_row, 0, "INT"), tr_z_bot, z_top_flat, "FLOAT")
    top_reg_geo = b.set_pos(top_reg_grid, pos=_cyl_pos(b, r_top, tr_theta, tr_z))

    n_m2 = b.imath("SUBTRACT", ring_verts, 2)
    n_m1 = b.imath("SUBTRACT", ring_verts, 1)
    t0 = b.math("MULTIPLY", n_m2, dtheta)
    t1 = b.math("MULTIPLY", n_m1, dtheta)
    t2 = 2.0 * math.pi

    zt_b0 = b.math("SUBTRACT", z_h, b.math("MULTIPLY", b.math("DIVIDE", n_m2, ring_verts), pitch))
    zt_b1 = b.math("SUBTRACT", z_h, b.math("MULTIPLY", b.math("DIVIDE", n_m1, ring_verts), pitch))

    top_right_pts = [
        z_top_flat,
        z_h,
        b.math("SUBTRACT", z_h, zsub1),
        b.math("SUBTRACT", z_h, zsub2),
        b.math("SUBTRACT", z_h, zsub3),
        b.math("SUBTRACT", z_h, pitch),
    ]
    top_bridge = _build_1_to_5_bridge(
        b,
        r_top,
        t0,
        t1,
        t2,
        z_top_flat,
        z_top_flat,
        zt_b0,
        zt_b1,
        top_right_pts,
    )
    b.link(b.join(top_reg_geo, top_bridge), out_geo)
    return tree


def create_thread_bot_transition_group(
    name: str = "Bolt_GN_ThreadBotTransition",
) -> bpy.types.GeometryNodeTree:
    """Shared node group bridging helix bottom boundary (N + 4) down to flat N-vertex ring at z_bot_flat."""
    tree = bpy.data.node_groups.get(name)
    if tree is None:
        tree = bpy.data.node_groups.new(name, "GeometryNodeTree")

    b = NodeBuilder(tree)
    ring_verts = b.in_socket("Ring Verts", "NodeSocketInt", default=36, min_val=12)
    r_bot = b.in_socket("Radius", "NodeSocketFloat", default=0.003, min_val=1e-6)
    z_bot_0 = b.in_socket("Z Bot 0", "NodeSocketFloat", default=0.0)
    z_bot_flat = b.in_socket("Z Bot Flat", "NodeSocketFloat", default=0.0)
    pitch = b.in_socket("Pitch", "NodeSocketFloat", default=0.0002, min_val=1e-6)
    zsub1 = b.in_socket("Z Sub 1", "NodeSocketFloat", default=0.0)
    zsub2 = b.in_socket("Z Sub 2", "NodeSocketFloat", default=0.0)
    zsub3 = b.in_socket("Z Sub 3", "NodeSocketFloat", default=0.0)
    out_geo = b.out_socket("Geometry", "NodeSocketGeometry")

    dtheta = b.math("DIVIDE", 2.0 * math.pi, ring_verts)
    vx_reg = b.imath("SUBTRACT", ring_verts, 1)

    bot_reg_grid = b.grid(1.0, 1.0, vx_reg, 2)
    br_idx = b.index()
    br_row = b.imath("FLOORED_MODULO", br_idx, 2)
    br_col = b.imath("ADD", b.imath("DIVIDE_FLOOR", br_idx, 2), 2)
    br_theta = b.math("MULTIPLY", br_col, dtheta)
    br_z_top = b.math("SUBTRACT", z_bot_0, b.math("MULTIPLY", b.math("DIVIDE", br_col, ring_verts), pitch))
    br_z = b.switch(b.cmp("EQUAL", br_row, 0, "INT"), z_bot_flat, br_z_top, "FLOAT")
    bot_reg_geo = b.set_pos(bot_reg_grid, pos=_cyl_pos(b, r_bot, br_theta, br_z))

    t0 = 0.0
    t1 = dtheta
    t2 = b.math("MULTIPLY", 2.0, dtheta)

    zb_t1 = b.math("SUBTRACT", z_bot_0, b.math("MULTIPLY", b.math("DIVIDE", 1.0, ring_verts), pitch))
    zb_t2 = b.math("SUBTRACT", z_bot_0, b.math("MULTIPLY", b.math("DIVIDE", 2.0, ring_verts), pitch))

    bot_left_pts = [
        z_bot_0,
        b.math("SUBTRACT", z_bot_0, zsub1),
        b.math("SUBTRACT", z_bot_0, zsub2),
        b.math("SUBTRACT", z_bot_0, zsub3),
        b.math("SUBTRACT", z_bot_0, pitch),
        z_bot_flat,
    ]
    bot_bridge = _build_5_to_1_bridge(
        b,
        r_bot,
        t0,
        t1,
        t2,
        bot_left_pts,
        zb_t1,
        zb_t2,
        z_bot_flat,
        z_bot_flat,
    )
    b.link(b.join(bot_reg_geo, bot_bridge), out_geo)
    return tree


def _cylinder_strip(b, ring_verts, radius, top, bottom):
    dtheta = b.math("DIVIDE", 2.0 * math.pi, ring_verts)
    vx = b.imath("ADD", ring_verts, 1)
    shank_grid = b.grid(1.0, 1.0, vx, 2)
    s_idx = b.index()
    s_row = b.imath("FLOORED_MODULO", s_idx, 2)
    s_col = b.imath("DIVIDE_FLOOR", s_idx, 2)
    s_theta = b.math("MULTIPLY", s_col, dtheta)
    s_z = b.switch(b.cmp("EQUAL", s_row, 0, "INT"), bottom, top, "FLOAT")
    return b.set_pos(shank_grid, pos=_cyl_pos(b, radius, s_theta, s_z))


def _build_shank_cylinder(b: NodeBuilder, ring_verts, radius, shank_len):
    """Build an optional vertical cylinder spanning Z in [-shank_len, 0] (empty when shank_len <= 1e-6)."""
    z_shank_bot = b.math("MULTIPLY", shank_len, -1.0)
    shank_geo_raw = _cylinder_strip(b, ring_verts, radius, 0.0, z_shank_bot)
    has_shank = b.cmp("GREATER_THAN", shank_len, 1e-6, "FLOAT")
    empty_geo = b.add("GeometryNodeJoinGeometry").outputs["Geometry"]
    shank_geo = b.switch(has_shank, empty_geo, shank_geo_raw, "GEOMETRY")
    return shank_geo, z_shank_bot, has_shank


def _sample_point(b, geometry, index):
    sample = b.add("GeometryNodeSampleIndex", data_type="FLOAT_VECTOR", domain="POINT")
    b.link(geometry, sample.inputs["Geometry"])
    b.link(b.position(), sample.inputs["Value"])
    b.bind(sample.inputs["Index"], index)
    return sample.outputs["Value"]


def _remove_faces(b, geometry, selection):
    delete = b.add("GeometryNodeDeleteGeometry", domain="FACE", mode="ALL")
    b.link(geometry, delete.inputs["Geometry"])
    b.link(selection, delete.inputs["Selection"])
    return delete.outputs["Geometry"]


def _crest_cap(b, strip, last_column, reverse):
    """Turn the two extra edges back into the crest in a single 1:3 quad patch."""
    outer = b.imath("MULTIPLY", last_column, 6) if reverse else 0
    inner = b.imath("SUBTRACT", outer, 6) if reverse else 6
    def point(column, row):
        return _sample_point(b, strip, b.imath("ADD", column, row))

    upper, lower = point(outer, 1), point(outer, 4)
    shoulder_a, crest_a, crest_b, shoulder_b = [point(inner, row) for row in range(1, 5)]
    mid_a = b.mix(0.5, b.mix(1/3, upper, lower, "VECTOR"), crest_a, "VECTOR")
    mid_b = b.mix(0.5, b.mix(2/3, upper, lower, "VECTOR"), crest_b, "VECTOR")
    patch = b.join(
        _quad_from_pts(b, upper, mid_a, crest_a, shoulder_a),
        _quad_from_pts(b, upper, lower, mid_b, mid_a),
        _quad_from_pts(b, mid_a, mid_b, crest_b, crest_a),
        _quad_from_pts(b, mid_b, lower, shoulder_b, crest_b),
    )
    return b.flip_faces(patch) if reverse else patch


def _crest_strip(b, helix, ring_verts, rows, start, end, pitch, chamfer, is_internal):
    """Replace the two flanks and crest along one continuous unwrapped spiral.

    Work in integer columns across the angular seam. Sample the final runout
    positions so the strip and the base share exactly the same boundary.
    """
    # The cap occupies one column inside each end, independent of fade length.
    first = b.math("CEIL", b.math("MULTIPLY", start, ring_verts))
    last = b.math("FLOOR", b.math("MULTIPLY", end, ring_verts))
    length = b.imath("SUBTRACT", last, first)
    # External shoulders straddle the turn boundary; internal ones start at row 1.
    offset = 1 if is_internal else -1
    face_rows = b.imath("SUBTRACT", rows, 1)
    face_column = b.imath("DIVIDE_FLOOR", b.index(), face_rows)
    face_row = b.imath("SUBTRACT", b.imath("FLOORED_MODULO", b.index(), face_rows), offset)
    step = b.imath("MULTIPLY_ADD", b.imath("DIVIDE_FLOOR", face_row, 4), ring_verts, face_column)
    in_span = b.bmath("AND", b.cmp("GREATER_EQUAL", step, first, "INT"), b.cmp("LESS_THAN", step, last, "INT"))
    tooth_face = b.cmp("LESS_THAN", b.imath("FLOORED_MODULO", face_row, 4), 3, "INT")
    base = _remove_faces(b, helix, b.bmath("AND", in_span, tooth_face))

    column = b.imath("DIVIDE_FLOOR", b.index(), 6)
    step = b.imath("ADD", first, column)
    turn = b.imath("DIVIDE_FLOOR", step, ring_verts)
    angular_column = b.imath("FLOORED_MODULO", step, ring_verts)
    first_row = b.imath("MULTIPLY_ADD", turn, 4, offset)
    origin = b.imath("MULTIPLY_ADD", angular_column, rows, first_row)
    root_a, corner_a, corner_b, root_b = [
        _sample_point(b, helix, b.imath("ADD", origin, row)) for row in range(4)
    ]
    at_end = b.bmath("OR", b.cmp("EQUAL", column, 0, "INT"), b.cmp("EQUAL", column, length, "INT"))

    def distance(a, other):
        node = b.add("ShaderNodeVectorMath", operation="DISTANCE")
        b.link(a, node.inputs[0])
        b.link(other, node.inputs[1])
        return node.outputs["Value"]

    requested = b.math("MULTIPLY", pitch, b.math("MULTIPLY", chamfer, 0.1))
    width = distance(corner_a, corner_b)
    cut = b.math("MINIMUM", requested, b.math("MULTIPLY", width, 0.4))
    crest_fraction = b.math("DIVIDE", cut, width)

    def shoulder(corner, root):
        # Reserve an editable flank strip even at zero cut. Only the end
        # columns use the original corners to meet the four-row base.
        fraction = b.clamp(b.math("DIVIDE", cut, distance(corner, root)), 0.06, 0.4)
        return b.mix(b.switch(at_end, fraction, 0.0), corner, root, "VECTOR")

    profile = [
        root_a, shoulder(corner_a, root_a),
        b.mix(crest_fraction, corner_a, corner_b, "VECTOR"),
        b.mix(crest_fraction, corner_b, corner_a, "VECTOR"),
        shoulder(corner_b, root_b), root_b,
    ]
    position = b.index_switch(b.imath("FLOORED_MODULO", b.index(), 6), profile, "VECTOR")
    strip = b.set_pos(b.grid(1.0, 1.0, b.imath("ADD", length, 1), 6), pos=position)
    # Each end replaces three longitudinal faces by four turning quads.
    face_column = b.imath("DIVIDE_FLOOR", b.index(), 5)
    face_row = b.imath("FLOORED_MODULO", b.index(), 5)
    cap_column = b.bmath("OR", b.cmp("EQUAL", face_column, 0, "INT"),
                         b.cmp("EQUAL", face_column, b.imath("SUBTRACT", length, 1), "INT"))
    center = b.bmath("AND", b.cmp("GREATER_THAN", face_row, 0, "INT"), b.cmp("LESS_THAN", face_row, 4, "INT"))
    body = _remove_faces(b, strip, b.bmath("AND", cap_column, center))
    return b.join(base, body, _crest_cap(b, strip, length, False), _crest_cap(b, strip, length, True))


def _build_helical_thread_core(
    b: NodeBuilder,
    top_trans_tree: bpy.types.GeometryNodeTree,
    bot_trans_tree: bpy.types.GeometryNodeTree,
    *,
    ring_verts,
    nominal_h,
    final_h,
    pitch_req,
    depth_runout,
    width_runout,
    end_thickness,
    end_phase_offset,
    crest_chamfer,
    crest_frac,
    root_frac,
    upper_flank_ratio,
    z_top_flat,
    r_prof_rows: list,
    r_top_end,
    r_bot_end,
    is_internal: bool = False,
    z_shift=0.0,
    shared_profile_span=0.0,
):
    """Build shared pure-quad helical thread surface + top/bottom transition rings along -Z.

    Both external (bolt) and internal (nut) threads share:
    - Fixed top transition offset (z_top_flat - 0.19 * eff_pitch + z_shift)
    - Additive bottom end zone end_thickness (not deducted from nominal_h)
    - Shared profile_span = max(local, shared_profile_span) so Clearance never shifts active_turns
    - Actual Z-phase runout alignment (u + c_off) at both top and bottom
    - Strict bottom lock at z_final_end = z_top_flat - final_h
    """
    flank_total = b.math("MAXIMUM", b.math("SUBTRACT", 1.0, b.math("ADD", crest_frac, root_frac)), 0.02)
    u_ratio = b.clamp(upper_flank_ratio, 0.05, 0.95)
    upper_flank_frac = b.math("MULTIPLY", flank_total, u_ratio)
    lower_flank_frac = b.math("MULTIPLY", flank_total, b.math("SUBTRACT", 1.0, u_ratio))
    z1_frac = crest_frac
    z2_frac = b.math("ADD", crest_frac, lower_flank_frac)
    z3_frac = b.math("ADD", z2_frac, root_frac)

    c_off_ext = b.math("MULTIPLY", z1_frac, 0.5)
    c_off_int = b.mix(0.5, z2_frac, z3_frac)
    half_root = b.math("MULTIPLY", root_frac, 0.5)

    # Enclose all 4 active rows and keep the top_trans welding seam (u_phase <= 1.0) strictly unshifted
    top_extent = b.math(
        "MAXIMUM",
        c_off_int,
        b.math("ADD", upper_flank_frac, c_off_ext),
    )
    bot_extent = b.math(
        "MAXIMUM",
        b.math("ADD", lower_flank_frac, c_off_ext),
        b.math("ADD", upper_flank_frac, half_root),
    )
    local_profile_span = b.math("ADD", top_extent, bot_extent)
    profile_span = b.math("MAXIMUM", local_profile_span, shared_profile_span)
    min_factor = b.math("ADD", profile_span, 0.25 + THREAD_TRANS_MARGIN)

    # Additive bottom end thickness: nominal_h is pure thread core; end_t sits strictly below it
    end_t = b.math("MAXIMUM", end_thickness, 1e-4)
    min_end_guard = b.math("MAXIMUM", b.math("MULTIPLY", end_t, 0.10), 1e-6)
    avail_h_base = b.math("MAXIMUM", nominal_h, 1e-5)

    # End Phase Offset (0..0.5 turns) retracts only the bottom cutoff along the same locked helix
    min_avail_raw = b.math("MINIMUM", avail_h_base, b.math("MULTIPLY", pitch_req, min_factor))
    max_avail = b.math("MAXIMUM", b.math("SUBTRACT", final_h, min_end_guard), 1e-5)
    min_avail = b.math("MINIMUM", min_avail_raw, max_avail)
    avail_h = b.clamp(
        b.math("SUBTRACT", avail_h_base, b.math("MULTIPLY", b.clamp(end_phase_offset, 0.0, 0.5), pitch_req)),
        min_avail,
        max_avail,
    )

    eff_pitch = b.math("MINIMUM", pitch_req, b.math("DIVIDE", avail_h, min_factor))
    active_turns = b.math(
        "MAXIMUM",
        b.math("SUBTRACT", b.math("DIVIDE", avail_h, eff_pitch), b.math("ADD", profile_span, THREAD_TRANS_MARGIN)),
        0.25,
    )

    # Full-pitch zone [1.0, u_end] encloses every protruding crest + upper/lower flank vertex
    u_center_start = b.math("ADD", 1.0, top_extent)
    u_center_end = b.math("ADD", u_center_start, active_turns)
    full_span = b.math("ADD", active_turns, profile_span)
    u_end = b.math("ADD", 1.0, full_span)
    n_grid_turns = b.imath(
        "MAXIMUM",
        b.math("FLOOR", b.math("ADD", b.math("CEIL", b.math("ADD", u_end, 0.25)), 0.5)),
        2,
    )

    # Fixed top transition locks Z phase at z_top_flat - 0.19 * eff_pitch + z_shift.
    # Remaining headroom is absorbed strictly at the bottom transition so Bolt and Nut never drift out of phase.
    z_shift_lim = b.math("MULTIPLY", eff_pitch, THREAD_Z_SHIFT_MAX_FACTOR)
    eff_z_shift = b.clamp(z_shift, b.math("MULTIPLY", z_shift_lim, -1.0), z_shift_lim)
    top_gap = b.math("SUBTRACT", b.math("MULTIPLY", eff_pitch, THREAD_TOP_GAP_FACTOR), eff_z_shift)
    top_pitch = b.math("MULTIPLY", eff_pitch, THREAD_TOP_PITCH_FACTOR)
    top_total = b.math("ADD", top_gap, top_pitch)

    c_bot = b.math("SUBTRACT", b.math("ADD", n_grid_turns, 1.0), u_end)
    rem_h = b.math("MAXIMUM", b.math("SUBTRACT", avail_h, b.math("MULTIPLY", full_span, eff_pitch)), b.math("MULTIPLY", eff_pitch, THREAD_TRANS_MARGIN))
    rem_bot = b.math("MAXIMUM", b.math("SUBTRACT", rem_h, top_total), b.math("MULTIPLY", eff_pitch, 0.05))
    bot_pitch = b.math("MINIMUM", top_pitch, b.math("DIVIDE", rem_bot, b.math("ADD", c_bot, 0.15)))

    top_zsub1 = b.math("MULTIPLY", top_pitch, z1_frac)
    top_zsub2 = b.math("MULTIPLY", top_pitch, z2_frac)
    top_zsub3 = b.math("MULTIPLY", top_pitch, z3_frac)

    bot_zsub1 = b.math("MULTIPLY", bot_pitch, z1_frac)
    bot_zsub2 = b.math("MULTIPLY", bot_pitch, z2_frac)
    bot_zsub3 = b.math("MULTIPLY", bot_pitch, z3_frac)

    z_h = b.math("SUBTRACT", z_top_flat, top_gap)
    z_bot_0 = b.math(
        "SUBTRACT",
        b.math("SUBTRACT", z_h, top_pitch),
        b.math(
            "ADD",
            b.math("MULTIPLY", full_span, eff_pitch),
            b.math("MULTIPLY", b.math("SUBTRACT", n_grid_turns, u_end), bot_pitch),
        ),
    )
    z_core_end = b.math("SUBTRACT", z_top_flat, avail_h)
    z_final_end = b.math("SUBTRACT", z_top_flat, final_h)

    h_end_avail = b.math("MAXIMUM", b.math("SUBTRACT", z_core_end, z_final_end), 1e-6)
    h_end = b.math("MINIMUM", end_t, h_end_avail)
    z_end_top = b.math("ADD", z_final_end, h_end)

    dtheta = b.math("DIVIDE", 2.0 * math.pi, ring_verts)
    vx = b.imath("ADD", ring_verts, 1)
    vy_helix = b.imath("ADD", b.imath("MULTIPLY", n_grid_turns, 4), 1)

    helix_grid = b.grid(1.0, 1.0, vx, vy_helix)
    h_idx = b.index()
    h_row = b.imath("FLOORED_MODULO", h_idx, vy_helix)
    h_col = b.imath("DIVIDE_FLOOR", h_idx, vy_helix)

    h_turn = b.imath("DIVIDE_FLOOR", h_row, 4)
    h_sub = b.imath("FLOORED_MODULO", h_row, 4)
    h_theta = b.math("MULTIPLY", h_col, dtheta)
    col_frac = b.math("DIVIDE", h_col, ring_verts)

    u_phase = b.math("ADD", h_turn, col_frac)
    r_prof = b.index_switch(h_sub, r_prof_rows, "FLOAT")

    # The signed depth automatically reverses the weight for internal threads.
    crest_radius, floor_radius = (r_prof_rows[2], r_prof_rows[0]) if is_internal else (r_prof_rows[0], r_prof_rows[2])
    profile_depth = b.math("SUBTRACT", crest_radius, floor_radius)
    half_floor = b.math("MULTIPLY", crest_frac if is_internal else root_frac, 0.5)
    floor_offsets = [half_floor, b.math("MULTIPLY", half_floor, -1.0)]
    groove_offset = b.index_switch(h_sub, floor_offsets + [0.0, 0.0] if is_internal else [0.0, 0.0] + floor_offsets, "FLOAT")

    if is_internal:
        # Protruding internal tooth rows: (k,1), (k,2), (k,3), (k+1,0) at crest radius r_prof_rows[2] (r_min)
        u_tooth = b.switch(b.cmp("EQUAL", h_sub, 0, "INT"), u_phase, b.math("SUBTRACT", u_phase, 1.0), "FLOAT")
        c_off = c_off_int
        c_off_groove = c_off_ext
        du = b.index_switch(
            h_sub,
            [
                b.math("SUBTRACT", 1.0, c_off),
                b.math("SUBTRACT", z1_frac, c_off),
                b.math("SUBTRACT", z2_frac, c_off),
                b.math("SUBTRACT", z3_frac, c_off),
            ],
            "FLOAT",
        )
        top_relax_span = b.math("MINIMUM", 0.5, b.math("MAXIMUM", b.math("SUBTRACT", 1.0, crest_frac), 0.05))
        bot_relax_span = 0.15
    else:
        # Protruding external tooth rows: (k-1,3), (k,0), (k,1), (k,2) at crest radius r_prof_rows[0] (r_maj)
        u_tooth = b.switch(b.cmp("EQUAL", h_sub, 3, "INT"), u_phase, b.math("ADD", u_phase, 1.0), "FLOAT")
        c_off = c_off_ext
        c_off_groove = c_off_int
        du = b.index_switch(
            h_sub,
            [
                b.math("SUBTRACT", 0.0, c_off),
                b.math("SUBTRACT", z1_frac, c_off),
                b.math("SUBTRACT", z2_frac, c_off),
                b.math("SUBTRACT", b.math("SUBTRACT", z3_frac, 1.0), c_off),
            ],
            "FLOAT",
        )
        top_relax_span = b.math("MAXIMUM", upper_flank_frac, 1e-4)
        bot_relax_span = b.math("MINIMUM", 0.25, b.math("MAXIMUM", z2_frac, 1e-4))

    half_turns = b.math("MULTIPLY", active_turns, 0.5)
    depth_span = b.math("MINIMUM", b.mix(depth_runout, 1.0, MIN_RUNOUT_TURNS), half_turns)
    # Both strength and reach increase with width. Near 1 the cubic keeps
    # the tip nearly fixed while the start of the taper still moves.
    width = b.clamp(width_runout, 0.0, 1.0)
    width_span = b.math("MINIMUM", b.mix(width, MIN_RUNOUT_TURNS * 0.5, 0.5), half_turns)
    remaining = b.math("POWER", b.math("SUBTRACT", 1.0, width), 3.0)
    taper_depth = b.math("MULTIPLY", b.math("SUBTRACT", 1.0, remaining), 0.95)

    def smoothstep(distance, span):
        t = b.clamp(b.math("DIVIDE", distance, span), 0.0, 1.0)
        return b.math("MULTIPLY", b.math("MULTIPLY", t, t), b.math("SUBTRACT", 3.0, b.math("MULTIPLY", 2.0, t)))

    def envelope(distance, relax_span):
        height = smoothstep(distance, depth_span)
        full_width = smoothstep(distance, width_span)
        restored = smoothstep(b.math("MULTIPLY", distance, -1.0), relax_span)
        return height, b.math("SUBTRACT", 1.0, b.math("ADD", full_width, restored))

    def _end_runout_factors(delta_phase, delta_tooth, end_radius, relax_span):
        """Blend displacements, not centers: the tooth crosses a turn seam,
        while the two groove-floor rows always share the same grid phase.
        """
        groove_weight = b.clamp(b.math("DIVIDE", b.math("SUBTRACT", end_radius, floor_radius), profile_depth), 0.0, 1.0)
        tooth_height, tooth_amount = envelope(delta_tooth, relax_span)
        groove_height, groove_amount = envelope(delta_phase, b.math("MINIMUM", relax_span, upper_flank_frac))
        radial = b.mix(groove_weight, tooth_height, groove_height)
        tooth_shift = b.math("MULTIPLY", tooth_amount, b.math("MULTIPLY", du, -1.0))
        groove_shift = b.math("MULTIPLY", groove_amount, groove_offset)
        return radial, b.mix(groove_weight, tooth_shift, groove_shift)

    u_tooth_center = b.math("ADD", u_tooth, c_off)
    u_groove_center = b.math("ADD", u_phase, c_off_groove)

    s_in, shift_in = _end_runout_factors(
        b.math("SUBTRACT", u_groove_center, u_center_start),
        b.math("SUBTRACT", u_tooth_center, u_center_start),
        r_top_end,
        top_relax_span,
    )
    s_out, shift_out = _end_runout_factors(
        b.math("SUBTRACT", u_center_end, u_groove_center),
        b.math("SUBTRACT", u_center_end, u_tooth_center),
        r_bot_end,
        bot_relax_span,
    )

    r_after_in = b.mix(s_in, r_top_end, r_prof)
    h_r = b.mix(s_out, r_bot_end, r_after_in)

    base_phase = b.math("ADD", u_tooth_center, du)
    u_helix = b.math("MULTIPLY_ADD", taper_depth, b.math("ADD", shift_in, shift_out), base_phase)

    u_top = b.clamp(u_helix, 0.0, 1.0)
    u_mid = b.clamp(b.math("SUBTRACT", u_helix, 1.0), 0.0, full_span)
    u_bot = b.math("MAXIMUM", b.math("SUBTRACT", u_helix, u_end), 0.0)
    z_drop = b.math(
        "ADD",
        b.math("ADD", b.math("MULTIPLY", u_top, top_pitch), b.math("MULTIPLY", u_mid, eff_pitch)),
        b.math("MULTIPLY", u_bot, bot_pitch),
    )
    h_z = b.math("SUBTRACT", z_h, z_drop)

    helix_geo = b.set_pos(helix_grid, pos=_cyl_pos(b, h_r, h_theta, h_z))
    strip_start = b.math("SUBTRACT", u_center_start, c_off)
    strip_end = b.math("SUBTRACT", u_center_end, c_off)
    helix_geo = _crest_strip(b, helix_geo, ring_verts, vy_helix, strip_start, strip_end,
                             eff_pitch, crest_chamfer, is_internal)

    top_support = b.mix(0.25, z_top_flat, z_h)
    bot_support = b.mix(0.25, z_core_end, b.math("SUBTRACT", z_bot_0, bot_pitch))
    top_trans = b.group(
        top_trans_tree,
        **{
            "Ring Verts": ring_verts,
            "Radius": r_top_end,
            "Z Top Flat": top_support,
            "Z Helix": z_h,
            "Pitch": top_pitch,
            "Z Sub 1": top_zsub1,
            "Z Sub 2": top_zsub2,
            "Z Sub 3": top_zsub3,
        },
    ).outputs["Geometry"]
    bot_trans = b.group(
        bot_trans_tree,
        **{
            "Ring Verts": ring_verts,
            "Radius": r_bot_end,
            "Z Bot 0": z_bot_0,
            "Z Bot Flat": bot_support,
            "Pitch": bot_pitch,
            "Z Sub 1": bot_zsub1,
            "Z Sub 2": bot_zsub2,
            "Z Sub 3": bot_zsub3,
        },
    ).outputs["Geometry"]

    top_trans = b.join(_cylinder_strip(b, ring_verts, r_top_end, z_top_flat, top_support), top_trans)
    bot_trans = b.join(bot_trans, _cylinder_strip(b, ring_verts, r_bot_end, bot_support, z_end_top))
    end_pitch = b.math("MINIMUM", top_pitch, bot_pitch)
    return top_trans, helix_geo, bot_trans, end_pitch, z_end_top, z_final_end


def create_external_thread_group(
    top_trans_tree: bpy.types.GeometryNodeTree,
    bot_trans_tree: bpy.types.GeometryNodeTree,
    quad_cap_tree: bpy.types.GeometryNodeTree,
    name: str = "Bolt_GN_ExternalThread",
) -> bpy.types.GeometryNodeTree:
    """Create the pure-quad External Thread + Shank sub-node-group."""
    tree = bpy.data.node_groups.get(name)
    if tree is None:
        tree = bpy.data.node_groups.new(name, "GeometryNodeTree")

    b = NodeBuilder(tree)

    ring_verts = b.in_socket("Ring Verts", "NodeSocketInt", default=36, min_val=12)
    shank_len = b.in_socket("Shank Length", "NodeSocketFloat", default=0.0, min_val=0.0, subtype="DISTANCE")
    shank_dia = b.in_socket("Shank Diameter", "NodeSocketFloat", default=0.006, min_val=1e-6, subtype="DISTANCE")
    thread_height = b.in_socket("Thread Height", "NodeSocketFloat", default=0.012, min_val=1e-6, subtype="DISTANCE")
    tip_clearance = b.in_socket("Tip Clearance", "NodeSocketFloat", default=0.0, min_val=0.0, subtype="DISTANCE")
    major_dia = b.in_socket("Major Diameter", "NodeSocketFloat", default=0.006, min_val=1e-6, subtype="DISTANCE")
    minor_dia = b.in_socket("Minor Diameter", "NodeSocketFloat", default=0.004917, min_val=1e-6, subtype="DISTANCE")
    pitch_in = b.in_socket("Pitch", "NodeSocketFloat", default=0.001, min_val=1e-6, subtype="DISTANCE")
    crest_pct = b.in_socket("Crest Percent", "NodeSocketFloat", default=12.5, min_val=1.0, max_val=80.0)
    root_pct = b.in_socket("Root Percent", "NodeSocketFloat", default=25.0, min_val=1.0, max_val=80.0)
    upper_flank_ratio = b.in_socket("Upper Flank Ratio", "NodeSocketFloat", default=0.5, min_val=0.05, max_val=0.95)
    z_shift = b.in_socket("Z Shift", "NodeSocketFloat", default=0.0, subtype="DISTANCE")
    depth_runout_in = b.in_socket("Depth Runout", "NodeSocketFloat", default=DEFAULT_DEPTH_RUNOUT, min_val=0.0, max_val=1.0)
    width_runout_in = b.in_socket("Width Runout", "NodeSocketFloat", default=DEFAULT_WIDTH_RUNOUT, min_val=0.0, max_val=1.0)
    crest_chamfer = b.in_socket("Crest Chamfer", "NodeSocketFloat", default=0.0, min_val=0.0, max_val=1.0)
    end_thickness_in = b.in_socket("End Thickness", "NodeSocketFloat", default=0.00065, min_val=0.0001, subtype="DISTANCE")
    end_phase_offset_in = b.in_socket("End Phase Offset", "NodeSocketFloat", default=0.0, min_val=0.0, max_val=0.5)
    profile_span_in = b.in_socket("Profile Span", "NodeSocketFloat", default=0.0, min_val=0.0)
    out_geo = b.out_socket("Geometry", "NodeSocketGeometry")

    r_shank = b.math("MULTIPLY", shank_dia, 0.5)
    r_maj = b.math("MULTIPLY", major_dia, 0.5)
    r_min = b.math("MULTIPLY", minor_dia, 0.5)
    r_tip_edge = r_min
    r_tip_end = b.math("MULTIPLY", r_min, 0.72)

    pitch_req = b.math("MAXIMUM", pitch_in, 1e-5)
    crest_frac = b.clamp(b.math("DIVIDE", crest_pct, 100.0), 0.01, 0.85)
    root_frac = b.clamp(b.math("DIVIDE", root_pct, 100.0), 0.01, 0.85)

    # Tip clearance shortens only the end tip inside end_thickness without shifting turns
    end_t = b.math("MAXIMUM", end_thickness_in, 1e-4)
    bolt_total_h = b.math("ADD", thread_height, end_t)
    bolt_final_h_floor = b.math("MINIMUM", bolt_total_h, b.math("MULTIPLY", pitch_req, 1.5))
    bolt_final_h = b.math("MAXIMUM", b.math("SUBTRACT", bolt_total_h, b.math("MAXIMUM", tip_clearance, 0.0)), bolt_final_h_floor)

    # 1. Optional Shank cylinder spanning [-shank_len, 0]
    shank_geo, z_shank_bot, _ = _build_shank_cylinder(b, ring_verts, r_shank, shank_len)

    top_trans, helix_geo, bot_trans, end_pitch, z_chamfer_top, z_tip = _build_helical_thread_core(
        b,
        top_trans_tree,
        bot_trans_tree,
        ring_verts=ring_verts,
        nominal_h=thread_height,
        final_h=bolt_final_h,
        pitch_req=pitch_req,
        depth_runout=depth_runout_in,
        width_runout=width_runout_in,
        end_thickness=end_t,
        end_phase_offset=end_phase_offset_in,
        crest_chamfer=crest_chamfer,
        crest_frac=crest_frac,
        root_frac=root_frac,
        upper_flank_ratio=upper_flank_ratio,
        z_top_flat=z_shank_bot,
        r_prof_rows=[r_maj, r_maj, r_min, r_min],
        r_top_end=r_shank,
        r_bot_end=r_tip_edge,
        is_internal=False,
        z_shift=z_shift,
        shared_profile_span=profile_span_in,
    )

    dtheta = b.math("DIVIDE", 2.0 * math.pi, ring_verts)
    vx_shank = b.imath("ADD", ring_verts, 1)

    # 2. Conical tip chamfer band from (r_tip_edge, z_chamfer_top) to (r_tip_end, z_tip)
    chamf_grid = b.grid(1.0, 1.0, vx_shank, 2)
    c_idx = b.index()
    c_row = b.imath("FLOORED_MODULO", c_idx, 2)
    c_col = b.imath("DIVIDE_FLOOR", c_idx, 2)
    c_theta = b.math("MULTIPLY", c_col, dtheta)
    is_c_top = b.cmp("EQUAL", c_row, 0, "INT")
    c_r = b.switch(is_c_top, r_tip_end, r_tip_edge, "FLOAT")
    c_z = b.switch(is_c_top, z_tip, z_chamfer_top, "FLOAT")
    chamf_geo = b.set_pos(chamf_grid, pos=_cyl_pos(b, c_r, c_theta, c_z))

    # 3. Pure-quad bottom tip cap (facing -Z) via shared QuadCap node group
    bot_cap = b.group(
        quad_cap_tree,
        **{
            "Ring Verts": ring_verts,
            "Radius": r_tip_end,
            "Z": z_tip,
            "Flip Normal": True,
        },
    ).outputs["Geometry"]

    joined = b.join(shank_geo, top_trans, helix_geo, bot_trans, chamf_geo, bot_cap)
    merge_dist = b.math("MAXIMUM", b.math("MULTIPLY", end_pitch, 1e-4), 1e-7)
    merged = b.merge(joined, merge_dist)
    b.link(merged, out_geo)
    return tree


def create_internal_thread_group(
    top_trans_tree: bpy.types.GeometryNodeTree,
    bot_trans_tree: bpy.types.GeometryNodeTree,
    name: str = "Bolt_GN_InternalThread",
) -> bpy.types.GeometryNodeTree:
    """Create a pure-quad Internal Thread + optional Shank Bore (for Nuts) spanning Z = [-(shank_len + height + end_clr), 0].

    - When Shank Length > 0: smooth cylindrical bore of radius R_shank spans [-shank_len, 0],
      connecting 1:1 to the top flat ring of the nut outer body at (R_shank, 0).
    - When Shank Length == 0: top flat ring terminates flush at (R_maj, 0).
    - Bottom flat ring terminates flush at radius R_maj at Z = -(shank_len + height + end_clr).
    - Normals face INWARD (towards the Z axis), ready to weld 1:1 with the nut body.
    """
    tree = bpy.data.node_groups.get(name)
    if tree is None:
        tree = bpy.data.node_groups.new(name, "GeometryNodeTree")

    b = NodeBuilder(tree)

    ring_verts = b.in_socket("Ring Verts", "NodeSocketInt", default=36, min_val=12)
    shank_len = b.in_socket("Shank Length", "NodeSocketFloat", default=0.0, min_val=0.0, subtype="DISTANCE")
    shank_dia = b.in_socket("Shank Diameter", "NodeSocketFloat", default=0.006, min_val=1e-6, subtype="DISTANCE")
    height = b.in_socket("Height", "NodeSocketFloat", default=0.005, min_val=1e-6, subtype="DISTANCE")
    end_clearance = b.in_socket("End Clearance", "NodeSocketFloat", default=0.0, min_val=0.0, subtype="DISTANCE")
    major_dia = b.in_socket("Major Diameter", "NodeSocketFloat", default=0.006, min_val=1e-6, subtype="DISTANCE")
    minor_dia = b.in_socket("Minor Diameter", "NodeSocketFloat", default=0.004917, min_val=1e-6, subtype="DISTANCE")
    pitch_in = b.in_socket("Pitch", "NodeSocketFloat", default=0.001, min_val=1e-6, subtype="DISTANCE")
    crest_pct = b.in_socket("Crest Percent", "NodeSocketFloat", default=12.5, min_val=1.0, max_val=80.0)
    root_pct = b.in_socket("Root Percent", "NodeSocketFloat", default=25.0, min_val=1.0, max_val=80.0)
    upper_flank_ratio = b.in_socket("Upper Flank Ratio", "NodeSocketFloat", default=0.5, min_val=0.05, max_val=0.95)
    z_shift = b.in_socket("Z Shift", "NodeSocketFloat", default=0.0, subtype="DISTANCE")
    depth_runout_in = b.in_socket("Depth Runout", "NodeSocketFloat", default=DEFAULT_DEPTH_RUNOUT, min_val=0.0, max_val=1.0)
    width_runout_in = b.in_socket("Width Runout", "NodeSocketFloat", default=DEFAULT_WIDTH_RUNOUT, min_val=0.0, max_val=1.0)
    crest_chamfer = b.in_socket("Crest Chamfer", "NodeSocketFloat", default=0.0, min_val=0.0, max_val=1.0)
    end_thickness_in = b.in_socket("End Thickness", "NodeSocketFloat", default=0.00065, min_val=0.0001, subtype="DISTANCE")
    end_phase_offset_in = b.in_socket("End Phase Offset", "NodeSocketFloat", default=0.0, min_val=0.0, max_val=0.5)
    profile_span_in = b.in_socket("Profile Span", "NodeSocketFloat", default=0.0, min_val=0.0)
    out_geo = b.out_socket("Geometry", "NodeSocketGeometry")

    r_shank = b.math("MULTIPLY", shank_dia, 0.5)
    r_maj = b.math("MULTIPLY", major_dia, 0.5)
    r_min = b.math("MULTIPLY", minor_dia, 0.5)
    pitch_req = b.math("MAXIMUM", pitch_in, 1e-5)

    crest_frac = b.clamp(b.math("DIVIDE", crest_pct, 100.0), 0.01, 0.85)
    root_frac = b.clamp(b.math("DIVIDE", root_pct, 100.0), 0.01, 0.85)

    shank_geo, z_shank_bot, has_shank = _build_shank_cylinder(b, ring_verts, r_shank, shank_len)
    z_top_flat = b.switch(has_shank, 0.0, z_shank_bot, "FLOAT")
    end_t = b.math("MAXIMUM", end_thickness_in, 1e-4)
    final_h = b.math("ADD", b.math("ADD", height, end_t), b.math("MAXIMUM", end_clearance, 0.0))

    top_trans, helix_geo, bot_trans, end_pitch, z_end_top, z_bot_flat = _build_helical_thread_core(
        b,
        top_trans_tree,
        bot_trans_tree,
        ring_verts=ring_verts,
        nominal_h=height,
        final_h=final_h,
        pitch_req=pitch_req,
        depth_runout=depth_runout_in,
        width_runout=width_runout_in,
        end_thickness=end_t,
        end_phase_offset=end_phase_offset_in,
        crest_chamfer=crest_chamfer,
        crest_frac=crest_frac,
        root_frac=root_frac,
        upper_flank_ratio=upper_flank_ratio,
        z_top_flat=z_top_flat,
        r_prof_rows=[r_maj, r_maj, r_min, r_min],
        r_top_end=r_shank,
        r_bot_end=r_maj,
        is_internal=True,
        z_shift=z_shift,
        shared_profile_span=profile_span_in,
    )
    end_guard = _cylinder_strip(b, ring_verts, r_maj, z_end_top, z_bot_flat)

    joined = b.join(shank_geo, top_trans, helix_geo, bot_trans, end_guard)
    flipped = b.flip_faces(joined)
    merge_dist = b.math("MAXIMUM", b.math("MULTIPLY", end_pitch, 1e-4), 1e-7)
    merged = b.merge(flipped, merge_dist)
    b.link(merged, out_geo)
    return tree
