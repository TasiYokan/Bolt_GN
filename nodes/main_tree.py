# SPDX-License-Identifier: GPL-3.0-or-later
"""Main Bolt_GN Geometry Nodes tree assembling Bolts, Nuts, Drive Bits, Threads & Shading."""

import math
from pathlib import Path
import bpy
from ..presets import (
    DEFAULT_DEPTH_RUNOUT,
    DEFAULT_WIDTH_RUNOUT,
    depth_runout_from_turns,
)
from .builder import NodeBuilder
from .quad_cap import create_quad_cap_group
from .thread import (
    THREAD_END_SCALE,
    compute_profile_normal_clearance,
    create_external_thread_group,
    create_internal_thread_group,
    create_thread_bot_transition_group,
    create_thread_top_transition_group,
)
from .heads import create_heads_group
from .bits import create_bit_profile_group, create_bits_group
from .nuts import create_nuts_group

MAIN_TREE_NAME = "Bolt_GN_Main"
MAIN_TREE_VERSION = 1
THREAD_SEPARATOR = ""
ASSET_BLEND_PATH = Path(__file__).resolve().parent.parent / "assets" / "bolt_nodes.blend"

# Stable mapping from logical parameter key -> interface socket display name
SOCKET_SPECS: dict[str, str] = {
    "model_type": "Model Type",
    "head_type": "Head Type",
    "head_size": "Head Size",
    "head_height": "Head Height",
    "head_sides": "Head Sides",
    "countersink_angle": "Countersink Angle",
    "flange_dia": "Flange Diameter",
    "bit_type": "Bit Type",
    "bit_size": "Bit Size",
    "bit_depth": "Bit Depth",
    "bit_sides": "Bit Sides",
    "security_pin": "Security Pin",
    "nut_type": "Nut Type",
    "nut_size": "Nut Size",
    "nut_sides": "Nut Sides",
    "cap_thickness": "Cap Thickness",
    "shank_length": "Shank Length",
    "shank_dia": "Shank Diameter",
    "thread_height": "Thread Height",
    "extra_height": "Extra Height",
    "major_dia": "Major Diameter",
    "minor_dia": "Minor Diameter",
    "pitch": "Pitch",
    "crest_percent": "Crest Percent",
    "root_percent": "Root Percent",
    "upper_flank_ratio": "Upper Flank Ratio",
    "crest_chamfer": "Crest Chamfer",
    "depth_runout": "Depth Runout",
    "width_runout": "Width Runout",
    "end_thickness": "End Thickness",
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

    p_head = b.panel("Bolt Head", closed=False)
    head_type = b.in_socket("Head Type", "NodeSocketMenu", panel=p_head, key="head_type")
    head_size = b.in_socket("Head Size", "NodeSocketFloat", default=0.010, min_val=1e-6, max_val=1e4, subtype="DISTANCE", panel=p_head, key="head_size")
    head_height = b.in_socket("Head Height", "NodeSocketFloat", default=0.004, min_val=1e-6, max_val=1e4, subtype="DISTANCE", panel=p_head, key="head_height")
    head_sides = b.in_socket("Head Sides", "NodeSocketInt", default=6, min_val=3, max_val=16, panel=p_head, key="head_sides")
    cs_angle = b.in_socket("Countersink Angle", "NodeSocketFloat", default=math.pi * 0.5, min_val=0.5, max_val=2.62, subtype="ANGLE", panel=p_head, key="countersink_angle")
    flange_dia = b.in_socket("Flange Diameter", "NodeSocketFloat", default=0.01022, min_val=1e-6, max_val=1e4, subtype="DISTANCE", panel=p_head, key="flange_dia")

    p_bit = b.panel("Drive Bit", closed=False)
    bit_type = b.in_socket("Bit Type", "NodeSocketMenu", panel=p_bit, key="bit_type")
    bit_size = b.in_socket("Bit Size", "NodeSocketFloat", default=0.005, min_val=1e-6, max_val=1e4, subtype="DISTANCE", panel=p_bit, key="bit_size")
    bit_depth = b.in_socket("Bit Depth", "NodeSocketFloat", default=0.003, min_val=1e-6, max_val=1e4, subtype="DISTANCE", panel=p_bit, key="bit_depth")
    bit_sides = b.in_socket("Bit Sides", "NodeSocketInt", default=6, min_val=3, max_val=16, panel=p_bit, key="bit_sides")
    security_pin = b.in_socket("Security Pin", "NodeSocketBool", default=False, panel=p_bit, key="security_pin")

    p_nut = b.panel("Nut", closed=False)
    nut_type = b.in_socket("Nut Type", "NodeSocketMenu", panel=p_nut, key="nut_type")
    nut_size = b.in_socket("Nut Size", "NodeSocketFloat", default=0.010, min_val=1e-6, max_val=1e4, subtype="DISTANCE", panel=p_nut, key="nut_size")
    nut_sides = b.in_socket("Nut Sides", "NodeSocketInt", default=6, min_val=3, max_val=16, panel=p_nut, key="nut_sides")
    cap_thickness = b.in_socket("Cap Thickness", "NodeSocketFloat", default=0.002, min_val=1e-6, max_val=1e4, subtype="DISTANCE", panel=p_nut, key="cap_thickness")

    p_thread = b.panel("Shank & Thread", closed=False)

    def thread_separator():
        separator = tree.interface.new_socket(name=THREAD_SEPARATOR, in_out="INPUT", socket_type="NodeSocketString", parent=p_thread)
        separator.hide_value = True
        separator.force_non_field = True

    shank_len = b.in_socket("Shank Length", "NodeSocketFloat", default=0.0, min_val=0.0, max_val=1e4, subtype="DISTANCE", panel=p_thread, key="shank_length")
    shank_dia = b.in_socket("Shank Diameter", "NodeSocketFloat", default=0.006, min_val=1e-6, max_val=1e4, subtype="DISTANCE", panel=p_thread, key="shank_dia")
    thread_separator()
    thread_height = b.in_socket("Thread Height", "NodeSocketFloat", default=0.012, min_val=1e-6, max_val=1e4, subtype="DISTANCE", panel=p_thread, key="thread_height")
    extra_height = b.in_socket(
        "Extra Height",
        "NodeSocketFloat",
        default=0.0,
        min_val=0.0,
        max_val=1e4,
        subtype="DISTANCE",
        panel=p_thread,
        key="extra_height",
        description="Additional non-standard thread height added on top of the locked standard height (0 = standard)",
    )
    major_dia = b.in_socket("Major Diameter", "NodeSocketFloat", default=0.006, min_val=1e-6, max_val=1e4, subtype="DISTANCE", panel=p_thread, key="major_dia")
    minor_dia = b.in_socket("Minor Diameter", "NodeSocketFloat", default=0.004917, min_val=1e-6, max_val=1e4, subtype="DISTANCE", panel=p_thread, key="minor_dia")
    pitch = b.in_socket("Pitch", "NodeSocketFloat", default=0.001, min_val=1e-6, max_val=1e3, subtype="DISTANCE", panel=p_thread, key="pitch")
    thread_separator()
    crest_pct = b.in_socket("Crest Percent", "NodeSocketFloat", default=12.5, min_val=1.0, max_val=80.0, panel=p_thread, key="crest_percent")
    root_pct = b.in_socket("Root Percent", "NodeSocketFloat", default=25.0, min_val=1.0, max_val=80.0, panel=p_thread, key="root_percent")
    upper_flank_ratio = b.in_socket(
        "Upper Flank Ratio",
        "NodeSocketFloat",
        default=0.5,
        min_val=0.05,
        max_val=0.95,
        subtype="FACTOR",
        panel=p_thread,
        key="upper_flank_ratio",
        description="Share of flank width on the +Z upper side (0.5 = symmetric; <0.5 = buttress thread with flatter upper flank)",
    )
    crest_chamfer = b.in_socket(
        "Crest Chamfer", "NodeSocketFloat", default=0.0, min_val=0.0, max_val=1.0,
        subtype="FACTOR", panel=p_thread, key="crest_chamfer",
        description="Trim both crest edges by up to 10% of pitch, limited by local tooth width",
    )
    thread_separator()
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
    end_thickness = b.in_socket(
        "End Thickness",
        "NodeSocketFloat",
        default=0.00065,
        min_val=0.0001,
        max_val=100.0,
        subtype="DISTANCE",
        panel=p_thread,
        key="end_thickness",
        description="Additive bottom end length below Thread Height + Extra Height (bolt tip chamfer / nut end guard); total length = Shank + Thread + Extra + End Thickness",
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
    thread_separator()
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
        default_item="Hex",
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
        default_item="Hex",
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
    (
        clr_normal,
        shank_clr_dia,
        shared_profile_span,
        (bolt_thread_clr_raw, bolt_z_shift, bolt_crest_pct, bolt_root_pct),
        (nut_thread_clr, nut_z_shift, nut_crest_pct, nut_root_pct),
    ) = compute_profile_normal_clearance(
        b, clearance, major_dia, minor_dia, pitch, crest_pct, root_pct, upper_flank_ratio
    )
    eff_thread_h = b.math("ADD", thread_height, extra_height)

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
    max_hole_r = b.math("MULTIPLY", head_size, max_hole_factor)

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
            "Head Size": head_size,
            "Head Height": head_height,
            "Head Sides": head_sides,
            "Countersink Angle": cs_angle,
            "Flange Diameter": flange_dia,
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
            "Thread Height": eff_thread_h,
            "Tip Clearance": clr_normal,
            "Major Diameter": bolt_major_dia,
            "Minor Diameter": bolt_minor_dia,
            "Pitch": pitch,
            "Crest Percent": bolt_crest_pct,
            "Crest Chamfer": crest_chamfer,
            "Root Percent": bolt_root_pct,
            "Upper Flank Ratio": upper_flank_ratio,
            "Z Shift": bolt_z_shift,
            "Depth Runout": depth_runout,
            "Width Runout": width_runout,
            "End Thickness": end_thickness,
            "End Phase Offset": end_phase_offset,
            "Profile Span": shared_profile_span,
        },
    )
    ext_thread_geo = ext_thread_node.outputs["Geometry"]

    bolt_joined = b.join(head_geo, bit_geo, ext_thread_geo)
    bolt_merge_dist = b.math("MULTIPLY", b.math("MINIMUM", b.math("MULTIPLY", pitch, THREAD_END_SCALE), head_size), 1e-4)
    bolt_metal = b.merge(bolt_joined, bolt_merge_dist)

    # ------------------------------------------------------------------
    # 5. Nut Branch (Metal Nut Body + Internal Thread, plus optional Nylon Insert)
    # ------------------------------------------------------------------
    nuts_node = b.group(
        nuts_tree,
        **{
            "Nut Type Index": nut_idx,
            "Ring Verts": ring_verts,
            "Nut Size": nut_size,
            "Shank Length": shank_len,
            "Shank Diameter": nut_shank_dia,
            "Thread Height": eff_thread_h,
            "Cap Thickness": cap_thickness,
            "Cap Clearance": clr_normal,
            "Nut Sides": nut_sides,
            "Flange Diameter": flange_dia,
            "Major Diameter": nut_major_dia,
            "Minor Diameter": nut_minor_dia,
            "Pitch": pitch,
            "Crest Percent": nut_crest_pct,
            "Crest Chamfer": crest_chamfer,
            "Root Percent": nut_root_pct,
            "Upper Flank Ratio": upper_flank_ratio,
            "Z Shift": nut_z_shift,
            "Depth Runout": depth_runout,
            "Width Runout": width_runout,
            "End Thickness": end_thickness,
            "End Phase Offset": end_phase_offset,
            "Profile Span": shared_profile_span,
        },
    )
    nut_geo = nuts_node.outputs["Geometry"]

    # ------------------------------------------------------------------
    # 6. Select Bolt vs Nut & Smooth by Angle
    # ------------------------------------------------------------------
    combined = b.switch(is_nut, bolt_metal, nut_geo, "GEOMETRY")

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
    depth_in_turns = old_tree.get("bolt_gn_version") == 27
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
                if depth_in_turns and socket.name == SOCKET_SPECS["depth_runout"]:
                    old_value = depth_runout_from_turns(old_value)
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
