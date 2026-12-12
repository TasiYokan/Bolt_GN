# SPDX-License-Identifier: GPL-3.0-or-later
"""Pure-quad disk & star-domain cap generator (zero triangles, zero center poles).

Given ring_verts = 4 * k, maps a (k+1) x (k+1) MeshGrid onto a disk/star domain
so that its 4*k boundary vertices align 1:1 with angles theta_i = 2*pi*i / ring_verts
in the Bolt_GN (R*sin(theta), R*cos(theta), Z) convention.
"""

import math
import bpy
from .builder import NodeBuilder


def build_quad_cap_fields(b: NodeBuilder, ring_verts):
    """Create a (k+1)x(k+1) grid and return (grid_mesh, r_inf, theta) fields.

    - r_inf in [0, 1]: concentric square-ring distance (1.0 on boundary).
    - theta: angle in radians matching (R*sin(theta), R*cos(theta)) on the boundary
      for both even and odd k = ring_verts // 4.
    """
    k = b.imath("MAXIMUM", b.imath("DIVIDE_FLOOR", ring_verts, 4), 1)
    verts_side = b.imath("ADD", k, 1)
    grid = b.grid(2.0, 2.0, verts_side, verts_side)

    u, v, _ = b.separate_xyz(b.position())
    ax = b.math("ABSOLUTE", u)
    ay = b.math("ABSOLUTE", v)
    r_inf = b.math("MAXIMUM", ax, ay)
    denom = b.math("MAXIMUM", r_inf, 1e-12)
    u_n = b.math("DIVIDE", u, denom)
    v_n = b.math("DIVIDE", v, denom)

    q_pi = math.pi * 0.25
    # Four perimeter edges:
    # Top    (ay >= ax and v >= 0): theta = +pi/4 * u_n
    # Bottom (ay >= ax and v <  0): theta =  pi   - pi/4 * u_n
    # Right  (ax >  ay and u >= 0): theta =  pi/2 - pi/4 * v_n
    # Left   (ax >  ay and u <  0): theta = 3pi/2 + pi/4 * v_n
    theta_top = b.math("MULTIPLY", q_pi, u_n)
    theta_bot = b.math("SUBTRACT", math.pi, b.math("MULTIPLY", q_pi, u_n))
    theta_right = b.math("SUBTRACT", math.pi * 0.5, b.math("MULTIPLY", q_pi, v_n))
    theta_left = b.math("ADD", math.pi * 1.5, b.math("MULTIPLY", q_pi, v_n))

    ay_ge_ax = b.cmp("GREATER_EQUAL", ay, ax)
    v_ge_0 = b.cmp("GREATER_EQUAL", v, 0.0)
    u_ge_0 = b.cmp("GREATER_EQUAL", u, 0.0)

    theta_tb = b.switch(v_ge_0, theta_bot, theta_top, "FLOAT")
    theta_rl = b.switch(u_ge_0, theta_left, theta_right, "FLOAT")
    theta_raw = b.switch(ay_ge_ax, theta_rl, theta_tb, "FLOAT")

    # For odd k (e.g. ring_verts=36 -> k=9), corners sit at +/-45 deg which is
    # half a step off from the 10 deg cylinder grid; shift by pi / (4*k).
    k_mod_2 = b.imath("FLOORED_MODULO", k, 2)
    is_odd = b.cmp("NOT_EQUAL", k_mod_2, 0, data_type="INT")
    shift_odd = b.math("DIVIDE", math.pi, b.imath("MULTIPLY", k, 4))
    theta_shift = b.switch(is_odd, 0.0, shift_odd, "FLOAT")
    theta = b.math("ADD", theta_raw, theta_shift)

    return grid, r_inf, theta


def place_quad_cap(b: NodeBuilder, ring_verts, radius_field_or_fn, z, flip=False):
    """Build and position a pure-quad cap.

    radius_field_or_fn may be a float/socket (circular cap) or callable(theta)->radius.
    """
    grid, r_inf, theta = build_quad_cap_fields(b, ring_verts)
    rad = radius_field_or_fn(theta) if callable(radius_field_or_fn) else radius_field_or_fn
    r = b.math("MULTIPLY", r_inf, rad)
    x = b.math("MULTIPLY", r, b.math("SINE", theta))
    y = b.math("MULTIPLY", r, b.math("COSINE", theta))
    cap = b.set_pos(grid, pos=b.combine_xyz(x, y, z))
    if flip is not False:
        cap = b.flip_faces(cap, selection=flip)
    return cap


def create_quad_cap_group(name: str = "Bolt_GN_QuadCap") -> bpy.types.GeometryNodeTree:
    """Create reusable circular pure-quad cap node group."""
    tree = bpy.data.node_groups.get(name)
    if tree is None:
        tree = bpy.data.node_groups.new(name, "GeometryNodeTree")

    b = NodeBuilder(tree)
    ring_verts = b.in_socket("Ring Verts", "NodeSocketInt", default=36, min_val=4)
    radius = b.in_socket("Radius", "NodeSocketFloat", default=0.003, min_val=0.0, subtype="DISTANCE")
    z_val = b.in_socket("Z", "NodeSocketFloat", default=0.0, subtype="DISTANCE")
    flip = b.in_socket("Flip Normal", "NodeSocketBool", default=False)
    out_geo = b.out_socket("Geometry", "NodeSocketGeometry")

    cap = place_quad_cap(b, ring_verts, radius, z_val, flip=flip)
    b.link(cap, out_geo)
    return tree
