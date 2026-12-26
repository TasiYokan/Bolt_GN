# SPDX-License-Identifier: GPL-3.0-or-later
"""Main Bolt_GN Geometry Nodes tree assembling Bolts, Nuts, Drive Bits, Threads & Shading."""

import math
from pathlib import Path
import bpy
from ..presets import (
    COMMON_DEFAULTS,
    DEFAULT_DEPTH_RUNOUT,
    DEFAULT_WIDTH_RUNOUT,
    DEFAULT_END_LENGTH,
)
from .builder import NodeBuilder
from .quad_cap import create_quad_cap_group
from .thread import (
    THREAD_END_SCALE,
    compute_profile_normal_clearance,
    transition_budget,
    create_external_thread_group,
    create_internal_thread_group,
    create_thread_bot_transition_group,
    create_thread_top_transition_group,
)
from .heads import create_heads_group
from .bits import create_bit_profile_group, create_bits_group
from .nuts import create_nuts_group, nut_shell

MAIN_TREE_NAME = "Bolt_GN_Main"
MAIN_TREE_VERSION = 1
THREAD_SEPARATOR = ""
ASSET_BLEND_PATH = Path(__file__).resolve().parent.parent / "assets" / "bolt_nodes.blend"

# Stable mapping from logical parameter key -> interface socket display name
SOCKET_SPECS: dict[str, str] = {
    "model_type": "Model Type",
    "head_type": "Head Type",
    "head_height": "Head Height",
    "head_sides": "Head Sides",
    "countersink_angle": "Countersink Angle",
    "bit_type": "Bit Type",
    "bit_size": "Bit Size",
    "bit_depth": "Bit Depth",
    "bit_sides": "Bit Sides",
    "security_pin": "Security Pin",
    "nut_type": "Nut Type",
    "nut_sides": "Nut Sides",
    "cap_thickness": "Cap Thickness",
    "shank_length": "Shank Length",
    "shank_dia": "Shank Diameter",
    "shell_dia": "Shell Diameter",
    "forward_height": "Forward Height",
    "backward_height": "Backward Height",
    "major_dia": "Major Diameter",
    "minor_dia": "Minor Diameter",
    "pitch": "Pitch",
    "taper": "Taper",
    "crest_angle": "Crest Angle",
    "crest_tilt": "Crest Tilt",
    "root_crest_ratio": "Root / Crest",
    "crest_chamfer": "Crest Chamfer",
    "depth_runout": "Depth Runout",
    "width_runout": "Width Runout",
    "end_length": "End Length",
    "tip_chamfer": "Tip Chamfer Limit",
    "end_phase_offset": "End Phase Offset",
    "clearance": "Clearance",
    "div_count": "Div Count",
    "smooth_angle": "Smooth Angle",
}


def get_socket_id_map(tree: bpy.types.GeometryNodeTree) -> dict[str, str]:
    """Return {logical_key: socket.identifier} for a Bolt_GN_Main node tree."""
    name_to_key = {display: key for key, display in SOCKET_SPECS.items()}
    mapping: dict[str, str] = {}
    for item in tree.interface.items_tree:
        if item.item_type == "SOCKET" and item.in_out == "INPUT":
            key = name_to_key.get(item.name)
            if key is not None:
                mapping[key] = item.identifier
    return mapping


def get_distance_socket_ids(tree: bpy.types.GeometryNodeTree) -> list[str]:
    """Return identifiers of all DISTANCE input sockets on a Bolt_GN_Main node tree."""
    return [
        item.identifier
        for item in tree.interface.items_tree
        if item.item_type == "SOCKET"
        and item.in_out == "INPUT"
        and getattr(item, "subtype", None) == "DISTANCE"
    ]


def _load_main_tree_from_asset() -> bpy.types.GeometryNodeTree | None:
    """Load Bolt_GN_Main (and its referenced sub-groups) from assets/bolt_nodes.blend.

    Returns None if the asset file is missing, unreadable, or its version does not match.
    """
    if not ASSET_BLEND_PATH.is_file():
        return None

    before = set(bpy.data.node_groups.keys())
    try:
        with bpy.data.libraries.load(str(ASSET_BLEND_PATH), link=False) as (data_from, data_to):
            if MAIN_TREE_NAME in data_from.node_groups:
                data_to.node_groups = [MAIN_TREE_NAME]
    except OSError:
        return None

    tree = bpy.data.node_groups.get(MAIN_TREE_NAME)
    if tree is not None and tree.get("bolt_gn_version") == MAIN_TREE_VERSION:
        return tree

    # Clean up stale/invalid datablocks loaded from an outdated asset before falling back
    for name in list(bpy.data.node_groups.keys()):
        if name not in before:
            bpy.data.node_groups.remove(bpy.data.node_groups[name])
    return None


def build_main_tree() -> bpy.types.GeometryNodeTree:
    """Build Bolt_GN_Main and all sub-groups from Python node definitions."""
    quad_cap_tree = create_quad_cap_group()
    top_trans_tree = create_thread_top_transition_group()
    bot_trans_tree = create_thread_bot_transition_group()
    ext_thread_tree = create_external_thread_group(top_trans_tree, bot_trans_tree, quad_cap_tree)
    int_thread_tree = create_internal_thread_group(top_trans_tree, bot_trans_tree)
    heads_tree = create_heads_group(quad_cap_tree)
    bit_profile_tree = create_bit_profile_group()
    bits_tree = create_bits_group(quad_cap_tree, bit_profile_tree)
    nuts_tree = create_nuts_group(int_thread_tree, quad_cap_tree)

    existing = bpy.data.node_groups.get(MAIN_TREE_NAME)
    tree = existing if existing is not None else bpy.data.node_groups.new(MAIN_TREE_NAME, "GeometryNodeTree")
    b = NodeBuilder(tree)

    # ------------------------------------------------------------------
    # Interface Panels & Sockets (M6 Coarse defaults, Blender native meters)
    # ------------------------------------------------------------------
    model_type = b.in_socket("Model Type", "NodeSocketMenu", key="model_type")

    def separator(panel):
        sock = tree.interface.new_socket(name=THREAD_SEPARATOR, in_out="INPUT", socket_type="NodeSocketString", parent=panel)
        sock.hide_value = True
        sock.force_non_field = True

    p_head = b.panel("Bolt", closed=False)
    head_type = b.in_socket("Head Type", "NodeSocketMenu", panel=p_head, key="head_type")
    head_height = b.in_socket("Head Height", "NodeSocketFloat", default=0.004, min_val=1e-6, max_val=1e4, subtype="DISTANCE", panel=p_head, key="head_height")
    head_sides = b.in_socket("Head Sides", "NodeSocketInt", default=6, min_val=3, max_val=16, panel=p_head, key="head_sides")
    cs_angle = b.in_socket("Countersink Angle", "NodeSocketFloat", default=math.pi * 0.5, min_val=0.5, max_val=2.62, subtype="ANGLE", panel=p_head, key="countersink_angle")

    bit_type = b.in_socket("Bit Type", "NodeSocketMenu", panel=p_head, key="bit_type")
    bit_size = b.in_socket("Bit Size", "NodeSocketFloat", default=0.005, min_val=1e-6, max_val=1e4, subtype="DISTANCE", panel=p_head, key="bit_size")
    bit_depth = b.in_socket("Bit Depth", "NodeSocketFloat", default=0.003, min_val=1e-6, max_val=1e4, subtype="DISTANCE", panel=p_head, key="bit_depth")
    bit_sides = b.in_socket("Bit Sides", "NodeSocketInt", default=6, min_val=3, max_val=16, panel=p_head, key="bit_sides")
    security_pin = b.in_socket("Security Pin", "NodeSocketBool", default=False, panel=p_head, key="security_pin")

    p_nut = b.panel("Nut", closed=False)
    nut_type = b.in_socket("Nut Type", "NodeSocketMenu", panel=p_nut, key="nut_type")
    nut_sides = b.in_socket("Nut Sides", "NodeSocketInt", default=6, min_val=3, max_val=16, panel=p_nut, key="nut_sides")
    cap_thickness = b.in_socket("Cap Thickness", "NodeSocketFloat", default=0.002, min_val=1e-6, max_val=1e4, subtype="DISTANCE", panel=p_nut, key="cap_thickness")

    p_thread = b.panel("Shank & Thread", closed=False)

    forward = b.in_socket("Forward Height", "NodeSocketFloat", default=0.012, min_val=0.0, max_val=1e4, subtype="DISTANCE", panel=p_thread, key="forward_height")
    backward = b.in_socket("Backward Height", "NodeSocketFloat", default=0.0, min_val=0.0, max_val=1e4, subtype="DISTANCE", panel=p_thread, key="backward_height")
    end_length = b.in_socket(
        "End Length", "NodeSocketFloat", default=DEFAULT_END_LENGTH, min_val=0.0,
        max_val=1e4, subtype="DISTANCE", panel=p_thread, key="end_length",
        description="Unthreaded end length including the bolt's 45 degree chamfer",
    )
    # Carry the physical limit through the same unit rescaling as other distances.
    tip_chamfer = b.in_socket("Tip Chamfer Limit", "NodeSocketFloat", default=DEFAULT_END_LENGTH,
                              subtype="DISTANCE", panel=p_head, key="tip_chamfer")
    b.input_sockets["tip_chamfer"].hide_in_modifier = True
    shank_len = b.in_socket("Shank Length", "NodeSocketFloat", default=0.0, min_val=0.0, max_val=1e4, subtype="DISTANCE", panel=p_thread, key="shank_length")
    separator(p_thread)
    major_dia = b.in_socket("Major Diameter", "NodeSocketFloat", default=0.006, min_val=1e-6, max_val=1e4, subtype="DISTANCE", panel=p_thread, key="major_dia")
    minor_dia = b.in_socket("Minor Diameter", "NodeSocketFloat", default=0.004917, min_val=1e-6, max_val=1e4, subtype="DISTANCE", panel=p_thread, key="minor_dia")
    shank_dia = b.in_socket("Shank Diameter", "NodeSocketFloat", default=0.006, min_val=1e-6, max_val=1e4, subtype="DISTANCE", panel=p_thread, key="shank_dia")
    shell_dia = b.in_socket(
        "Shell Diameter", "NodeSocketFloat", default=0.010, min_val=1e-6, max_val=1e4,
        subtype="DISTANCE", panel=p_thread, key="shell_dia",
        description="Head or nut outside diameter; across flats for hexagonal profiles",
    )
    separator(p_thread)
    pitch = b.in_socket("Pitch", "NodeSocketFloat", default=0.001, min_val=1e-6, max_val=1e3, subtype="DISTANCE", panel=p_thread, key="pitch")
    taper = b.in_socket(
        "Taper", "NodeSocketFloat", default=0.0, min_val=0.0, max_val=100.0,
        subtype="PERCENTAGE", panel=p_thread, key="taper",
        description="Diameter reduction per axial length from the bearing plane (0% parallel, 6.25% = 1:16 PT)",
    )
    crest_angle = b.in_socket(
        "Crest Angle", "NodeSocketFloat", default=COMMON_DEFAULTS["crest_angle"],
        min_val=math.radians(1), max_val=math.radians(178), subtype="ANGLE", panel=p_thread, key="crest_angle",
        description="Included flank angle, limited by pitch, thread depth and flat widths",
    )
    crest_tilt = b.in_socket(
        "Crest Tilt", "NodeSocketFloat", default=COMMON_DEFAULTS["crest_tilt"],
        min_val=-math.pi / 4, max_val=math.pi / 4, subtype="ANGLE", panel=p_thread, key="crest_tilt",
        description="Tilt from radial; positive reduces the +Z flank angle, zero is symmetric",
    )
    root_crest_ratio = b.in_socket(
        "Root / Crest", "NodeSocketFloat", default=COMMON_DEFAULTS["root_crest_ratio"],
        min_val=0.05, max_val=20.0, panel=p_thread, key="root_crest_ratio",
        description="Nominal root width divided by crest width before clearance (1 = equal, 2 = ISO)",
    )
    crest_chamfer = b.in_socket(
        "Crest Chamfer", "NodeSocketFloat", default=0.0, min_val=0.0, max_val=1.0,
        subtype="FACTOR", panel=p_thread, key="crest_chamfer",
        description="Trim both crest edges by up to 10% of pitch, limited by local tooth width",
    )
    separator(p_thread)
    depth_runout = b.in_socket(
        "Depth Runout",
        "NodeSocketFloat",
        default=DEFAULT_DEPTH_RUNOUT,
        min_val=0.0,
        max_val=1.0,
        subtype="FACTOR",
        panel=p_thread,
        key="depth_runout",
        description="Depth fade sharpness (0 = 1 turn, 1 = 0.1 turn), limited to half the thread",
    )
    width_runout = b.in_socket(
        "Width Runout",
        "NodeSocketFloat",
        default=DEFAULT_WIDTH_RUNOUT,
        min_val=0.0,
        max_val=1.0,
        subtype="FACTOR",
        panel=p_thread,
        key="width_runout",
        description="Higher values start narrowing earlier and keep a sharp tip (0 = constant width, 1 = 5% tip width)",
    )
    end_phase_offset = b.in_socket(
        "End Phase Offset",
        "NodeSocketFloat",
        default=0.0,
        min_val=0.0,
        max_val=0.5,
        subtype="FACTOR",
        panel=p_thread,
        key="end_phase_offset",
        description="Retract bottom thread runout cutoff by 0-0.5 turns along the locked helix without affecting thread mating or total length",
    )
    separator(p_thread)
    clearance = b.in_socket(
        "Clearance",
        "NodeSocketFloat",
        default=0.0,
        min_val=0.0,
        max_val=1e3,
        subtype="DISTANCE",
        panel=p_thread,
        key="clearance",
        description="Surface-normal allowance from basic ISO zero-line (Bolt shrinks inward by -g; Nut expands outward by +g)",
    )

    p_topo = b.panel("Topology & Shading", closed=True)
    div_count = b.in_socket("Div Count", "NodeSocketInt", default=36, min_val=32, max_val=256, panel=p_topo, key="div_count")
    smooth_angle = b.in_socket("Smooth Angle", "NodeSocketFloat", default=math.radians(35.0), min_val=0.0, max_val=math.pi, subtype="ANGLE", panel=p_topo, key="smooth_angle")

    out_geo = b.out_socket("Geometry", "NodeSocketGeometry")

    # ------------------------------------------------------------------
    # 1. Decode each Menu socket ONCE (Single Source of Truth)
    # ------------------------------------------------------------------
    is_nut = b.menu_switch(
        model_type,
        [("Bolt", False), ("Nut", True)],
        data_type="BOOLEAN",
        default_item="Bolt",
        interface_socket=b.input_sockets["model_type"],
    )
    head_idx = b.menu_switch(
        head_type,
        [
            ("Hex", 0),
            ("Cap", 1),
            ("Dome", 2),
            ("Countersink", 3),
            ("12-Point", 4),
            ("None", 5),
        ],
        data_type="INT",
        default_item=COMMON_DEFAULTS["head_type"],
        interface_socket=b.input_sockets["head_type"],
    )
    bit_idx = b.menu_switch(
        bit_type,
        [
            ("None", 0),
            ("Allen", 1),
            ("Torx", 2),
            ("Phillips", 3),
            ("Robertson", 4),
            ("N-Sided", 5),
            ("Star", 6),
            ("Double Square", 7),
            ("Double Hex", 8),
            ("XZN", 9),
            ("12-Spline", 10),
        ],
        data_type="INT",
        default_item="None",
        interface_socket=b.input_sockets["bit_type"],
    )
    nut_idx = b.menu_switch(
        nut_type,
        [("Hex", 0), ("Lock", 1), ("12-Point", 2), ("Cylinder", 3), ("Cap", 4)],
        data_type="INT",
        default_item=COMMON_DEFAULTS["nut_type"],
        interface_socket=b.input_sockets["nut_type"],
    )

    # ------------------------------------------------------------------
    # 2. Compute unified ring_verts (multiple of 4 and active feature symmetries)
    # ------------------------------------------------------------------
    head_sym = b.index_switch(head_idx, [head_sides, 1, 1, 1, 24, 1], data_type="INT")
    bit_sym = b.index_switch(bit_idx, [1, 6, 12, 8, 4, bit_sides, 12, 16, 24, 24, 24], data_type="INT")
    bolt_sym = b.imath("LCM", 4, b.imath("LCM", head_sym, bit_sym))

    nut_sym = b.index_switch(nut_idx, [nut_sides, nut_sides, 24, 1, 1], data_type="INT")
    nut_lcm = b.imath("LCM", 4, nut_sym)

    active_sym = b.switch(is_nut, bolt_sym, nut_lcm, "INT")
    ring_verts = b.imath("MULTIPLY", b.imath("DIVIDE_CEIL", b.imath("MAXIMUM", div_count, 32), active_sym), active_sym)

    # ------------------------------------------------------------------
    # 3. Shared 2D Profile Normal Clearance (Bolt shrinks -g; Nut expands +g)
    # ------------------------------------------------------------------
    thread_h = b.math("ADD", forward, backward)
    total_h = b.math("ADD", b.math("ADD", shank_len, thread_h), end_length)
    wall_budget, shell_inputs = nut_shell(b, nut_idx, shell_dia, major_dia, shank_dia, total_h, cap_thickness)
    (
        clr_normal,
        shank_clr_dia,
        shared_profile_span,
        (bolt_thread_clr_raw, bolt_z_shift, bolt_crest, bolt_root, bolt_top),
        (nut_thread_clr, nut_z_shift, nut_crest, nut_root, nut_top),
        upper_frac, lower_frac,
    ) = compute_profile_normal_clearance(
        b, clearance, major_dia, minor_dia, pitch, crest_angle, crest_tilt, root_crest_ratio,
        is_nut=is_nut, wall_budget=wall_budget,
    )
    # Assemble in bearing-plane coordinates. Only the helix needs the absolute
    # phase; one final translation places the bearing plane at +Backward Height.
    margin, extra, bolt_gap, nut_gap = transition_budget(b, pitch, bolt_z_shift, nut_z_shift)
    # Cancel the shared extra top reserve in the full-pitch helix, not in the runout.
    origin = b.math("DIVIDE", b.math("SUBTRACT", shank_len, backward), pitch)
    phase_pad = b.math("FRACT", b.math("ADD", origin, extra))

    # Bolt inward shrink (clamped to keep core positive and preserve thread height & flank angle)
    bolt_thread_clr = b.math("MINIMUM", bolt_thread_clr_raw, b.math("MULTIPLY", minor_dia, 0.9))
    bolt_shank_dia = b.math("MAXIMUM", b.math("SUBTRACT", shank_dia, shank_clr_dia), b.math("MULTIPLY", shank_dia, 0.1))
    bolt_major_dia = b.math("SUBTRACT", major_dia, bolt_thread_clr)
    bolt_minor_dia = b.math("SUBTRACT", minor_dia, bolt_thread_clr)

    # Nut outward expansion
    nut_shank_dia = b.math("ADD", shank_dia, shank_clr_dia)
    nut_major_dia = b.math("ADD", major_dia, nut_thread_clr)
    nut_minor_dia = b.math("ADD", minor_dia, nut_thread_clr)

    # ------------------------------------------------------------------
    # 4. Bolt Branch (Head + Drive Bit + External Thread)
    # ------------------------------------------------------------------
    has_head = b.index_switch(head_idx, [True, True, True, True, True, False], data_type="BOOLEAN")
    max_hole_factor = b.index_switch(head_idx, [0.40, 0.40, 0.40, 0.40, 0.32, 0.40], data_type="FLOAT")
    max_hole_r = b.math("MULTIPLY", shell_dia, max_hole_factor)

    bits_node = b.group(
        bits_tree,
        **{
            "Bit Type Index": bit_idx,
            "Ring Verts": ring_verts,
            "Top Z": 0.0,
            "Bit Size": bit_size,
            "Bit Depth": bit_depth,
            "Bit Sides": bit_sides,
            "Security Pin": security_pin,
            "Max Hole Radius": max_hole_r,
        },
    )
    bit_geo_local = bits_node.outputs["Geometry"]
    hole_radius = bits_node.outputs["Hole Radius"]

    heads_node = b.group(
        heads_tree,
        **{
            "Head Type Index": head_idx,
            "Ring Verts": ring_verts,
            "Head Size": shell_dia,
            "Head Height": head_height,
            "Head Sides": head_sides,
            "Countersink Angle": cs_angle,
            "Shank Diameter": bolt_shank_dia,
            "Hole Radius": hole_radius,
        },
    )
    head_geo = heads_node.outputs["Geometry"]
    head_top_z = heads_node.outputs["Top Z"]

    bit_geo_placed = b.transform(bit_geo_local, translation=b.combine_xyz(0.0, 0.0, head_top_z))
    empty_geo = b.add("GeometryNodeJoinGeometry").outputs["Geometry"]
    bit_geo = b.switch(has_head, empty_geo, bit_geo_placed, "GEOMETRY")

    ext_thread_node = b.group(
        ext_thread_tree,
        **{
            "Ring Verts": ring_verts,
            "Shank Length": shank_len,
            "Shank Diameter": bolt_shank_dia,
            "Thread Height": thread_h,
            "Total Height": total_h,
            "Phase Pad": phase_pad,
            "Tip Clearance": clr_normal,
            "Tip Chamfer Limit": tip_chamfer,
            "Taper": taper,
            "Major Diameter": bolt_major_dia,
            "Minor Diameter": bolt_minor_dia,
            "Pitch": pitch,
            "Crest Fraction": bolt_crest,
            "Crest Chamfer": crest_chamfer,
            "Root Fraction": bolt_root,
            "Upper Fraction": upper_frac,
            "Lower Fraction": lower_frac,
            "Top Gap": bolt_gap,
            "Top Extent": bolt_top,
            "Transition Margin": margin,
            "Depth Runout": depth_runout,
            "Width Runout": width_runout,
            "End Length": end_length,
            "End Phase Offset": end_phase_offset,
            "Profile Span": shared_profile_span,
        },
    )
    ext_thread_geo = ext_thread_node.outputs["Geometry"]

    bolt_joined = b.join(head_geo, bit_geo, ext_thread_geo)
    bolt_merge_dist = b.math("MULTIPLY", b.math("MINIMUM", b.math("MULTIPLY", pitch, THREAD_END_SCALE), shell_dia), 1e-4)
    bolt_metal = b.merge(bolt_joined, bolt_merge_dist)

    # ------------------------------------------------------------------
    # 5. Nut Branch (Metal Nut Body + Internal Thread, plus optional Nylon Insert)
    # ------------------------------------------------------------------
    nuts_node = b.group(
        nuts_tree,
        **{
            "Nut Type Index": nut_idx,
            "Ring Verts": ring_verts,
            **shell_inputs,
            "Shank Length": shank_len,
            "Shank Diameter": nut_shank_dia,
            "Thread Height": thread_h,
            "Total Height": total_h,
            "Phase Pad": phase_pad,
            "Cap Thickness": cap_thickness,
            "Floor Clearance": clr_normal,
            "Taper": taper,
            "Nut Sides": nut_sides,
            "Major Diameter": nut_major_dia,
            "Minor Diameter": nut_minor_dia,
            "Pitch": pitch,
            "Crest Fraction": nut_crest,
            "Crest Chamfer": crest_chamfer,
            "Root Fraction": nut_root,
            "Upper Fraction": upper_frac,
            "Lower Fraction": lower_frac,
            "Top Gap": nut_gap,
            "Top Extent": nut_top,
            "Transition Margin": margin,
            "Depth Runout": depth_runout,
            "Width Runout": width_runout,
            "End Length": end_length,
            "End Phase Offset": end_phase_offset,
            "Profile Span": shared_profile_span,
        },
    )
    nut_geo = nuts_node.outputs["Geometry"]

    # ------------------------------------------------------------------
    # 6. Select Bolt vs Nut & Smooth by Angle
    # ------------------------------------------------------------------
    combined = b.switch(is_nut, bolt_metal, nut_geo, "GEOMETRY")

    placed = b.transform(combined, translation=b.combine_xyz(0.0, 0.0, backward))
    combined = b.switch(b.cmp("GREATER_THAN", total_h, 0.0), empty_geo, placed, "GEOMETRY")
    smoothed = b.set_shade_smooth(combined, smooth=True, domain="FACE")
    is_sharp = b.cmp("GREATER_EQUAL", b.edge_angle(), smooth_angle, "FLOAT")
    final_geo = b.set_shade_smooth(smoothed, smooth=False, selection=is_sharp, domain="EDGE")

    b.link(final_geo, out_geo)
    tree["bolt_gn_version"] = MAIN_TREE_VERSION
    return tree


def collect_referenced_node_groups(root: bpy.types.NodeTree) -> list[bpy.types.NodeTree]:
    """Return root and every nested GeometryNodeGroup it references."""
    collected: list[bpy.types.NodeTree] = []
    seen: set[bpy.types.NodeTree] = set()
    stack = [root]
    while stack:
        tree = stack.pop()
        if tree in seen:
            continue
        seen.add(tree)
        collected.append(tree)
        for node in tree.nodes:
            sub_tree = getattr(node, "node_tree", None)
            if sub_tree is not None and sub_tree not in seen:
                stack.append(sub_tree)
    return collected


def _input_sockets(tree: bpy.types.GeometryNodeTree) -> list[bpy.types.NodeTreeInterfaceSocket]:
    return [item for item in tree.interface.items_tree
            if item.item_type == "SOCKET" and item.in_out == "INPUT" and item.name != THREAD_SEPARATOR]


def _upgrade_main_tree(
    old_tree: bpy.types.GeometryNodeTree, *, force_rebuild: bool = False,) -> bpy.types.GeometryNodeTree:
    """Replace an outdated Bolt_GN_Main with the current version and migrate modifier inputs by name."""
    old_sockets = _input_sockets(old_tree)
    snapshots = [
        (
            obj,
            modifier,
            {
                socket.name: (socket.socket_type, input_prop.value)
                for socket in old_sockets
                if (input_prop := getattr(modifier.properties.inputs, socket.identifier, None)) is not None
            },
        )
        for obj in bpy.data.objects
        for modifier in obj.modifiers
        if modifier.type == "NODES" and modifier.node_group == old_tree
    ]

    # Free canonical Bolt_GN_* names so the new tree loads/builds without .001 suffixes
    old_groups = collect_referenced_node_groups(old_tree)
    for index, group in enumerate(old_groups):
        group.name = f"__bolt_gn_legacy_{index}_{group.name}"

    new_tree = (None if force_rebuild else _load_main_tree_from_asset()) or build_main_tree()
    old_tree.user_remap(new_tree)

    while dead_groups := [group for group in old_groups if group.users == 0]:
        for group in dead_groups:
            old_groups.remove(group)
            bpy.data.node_groups.remove(group)

    new_sockets = _input_sockets(new_tree)
    for obj, modifier, old_values in snapshots:
        inputs = modifier.properties.inputs
        for socket in new_sockets:
            input_prop = getattr(inputs, socket.identifier, None)
            if input_prop is None:
                continue
            matched = old_values.get(socket.name)
            if matched is not None and matched[0] == socket.socket_type:
                old_value = matched[1]
                if socket.socket_type != "NodeSocketMenu" or old_value in {
                    item.identifier for item in input_prop.bl_rna.properties["value"].enum_items
                }:
                    input_prop.value = old_value
                    continue
            if hasattr(socket, "default_value"):
                input_prop.value = socket.default_value
        obj.update_tag()

    return new_tree


def upgrade_existing_main_tree() -> bpy.types.GeometryNodeTree | None:
    """Upgrade Bolt_GN_Main in the current file if an outdated copy exists."""
    existing = bpy.data.node_groups.get(MAIN_TREE_NAME)
    if existing is None or existing.get("bolt_gn_version") == MAIN_TREE_VERSION:
        return existing
    return _upgrade_main_tree(existing)


def get_or_create_main_tree(force_rebuild: bool = False) -> bpy.types.GeometryNodeTree:
    """Return Bolt_GN_Main, loading from assets/bolt_nodes.blend with Python fallback."""
    existing = bpy.data.node_groups.get(MAIN_TREE_NAME)
    if existing is not None:
        if not force_rebuild and existing.get("bolt_gn_version") == MAIN_TREE_VERSION:
            return existing
        return _upgrade_main_tree(existing, force_rebuild=force_rebuild)
    return (None if force_rebuild else _load_main_tree_from_asset()) or build_main_tree()
