# SPDX-License-Identifier: GPL-3.0-or-later
"""UI panels for Bolt_GN: Modifiers header bar + 3D View N-Panel."""

import math
import bpy
from bpy.types import Panel

from .nodes.main_tree import THREAD_SEPARATOR, get_socket_id_map
from .operators import (
    BOLT_GN_OT_add_bolt,
    BOLT_GN_OT_copy_params,
    BOLT_GN_OT_paste_params,
    BOLT_GN_OT_reset_params,
    find_bolt_gn_modifier,
    reset_targets,
)
from .nodes.nuts import nut_shell
from .nodes.thread import compute_profile_normal_clearance, THREAD_Z_SHIFT_MAX_FACTOR
from .presets import (
    MIN_END_RATIO, MAX_END_RATIO, MIN_THREAD_TURNS, THREAD_TRANS_MARGIN,
    THREAD_TOP_GAP_FACTOR, THREAD_TOP_PITCH_FACTOR, _SCALAR_MATH, profile_extents, thread_profile,
)


def _dimensions(mod):
    ids = get_socket_id_map(mod.node_group)
    inputs = mod.properties.inputs
    return {key: getattr(inputs, ids[key]) for key in (
        "pitch", "forward_height", "backward_height", "shank_length",
        "end_length_ratio", "major_dia", "minor_dia", "crest_angle", "crest_tilt", "root_crest_ratio",
        "clearance", "model_type", "nut_type", "shell_dia", "shank_dia", "cap_thickness",
    )}


def _profile(d):
    return thread_profile(
        d["major_dia"].value, d["minor_dia"].value, d["pitch"].value,
        d["crest_angle"].value, d["crest_tilt"].value, d["root_crest_ratio"].value,
    )


class _Scalar:
    """Evaluate the same shell and clearance formulas as the node builder."""
    @staticmethod
    def math(name, *args):
        return _SCALAR_MATH[name](*args)

    @staticmethod
    def clamp(value, low, high):
        return min(high, max(low, value))

    @staticmethod
    def switch(condition, off, on):
        return on if condition else off

    @staticmethod
    def cmp(operation, a, b, data_type):
        assert operation == "EQUAL"
        return a == b

    @staticmethod
    def index_switch(index, values, data_type):
        return values[index]


def _total(d):
    return (d["forward_height"].value + d["backward_height"].value
            + d["shank_length"].value + d["end_length_ratio"].value * d["pitch"].value)


def _reserves(d):
    """Return forward and backward reserves in pitches, split at the shank end."""
    pitch = d["pitch"].value
    nut = d["model_type"].value == "Nut"
    kind = ("Hex", "Lock", "12-Point", "Cylinder", "Cap").index(d["nut_type"].value)
    wall, _ = nut_shell(_Scalar, kind, d["shell_dia"].value, d["major_dia"].value,
                        d["shank_dia"].value, _total(d), d["cap_thickness"].value)
    _, _, span, bolt_side, nut_side, upper, lower = compute_profile_normal_clearance(
        _Scalar, d["clearance"].value, d["major_dia"].value, d["minor_dia"].value, pitch,
        d["crest_angle"].value, d["crest_tilt"].value, d["root_crest_ratio"].value,
        is_nut=nut, wall_budget=wall,
    )
    _, shift, crest, root = nut_side if nut else bolt_side
    top, _ = profile_extents((crest, root, upper, lower))
    top += THREAD_TOP_GAP_FACTOR + THREAD_TOP_PITCH_FACTOR
    top -= _Scalar.clamp(shift / pitch, -THREAD_Z_SHIFT_MAX_FACTOR, THREAD_Z_SHIFT_MAX_FACTOR)
    return span + THREAD_TRANS_MARGIN - top, top


def _turns(d):
    pitch = d["pitch"].value
    bottom, top = _reserves(d)
    forward = d["forward_height"].value / pitch - bottom
    total = forward + d["backward_height"].value / pitch - top
    if total < MIN_THREAD_TURNS:
        return 0.0, 0.0, 0.0
    forward = min(total, max(0.0, forward))
    return forward, total - forward, total


def _height(d, turns, backward):
    if turns == 0:
        return 0.0
    pitch = d["pitch"].value
    reserves = _reserves(d)
    other = d["forward_height" if backward else "backward_height"].value / pitch
    # When the opposite boundary lies inside its reserve, cover the deficit here.
    deficit = max(0.0, reserves[not backward] - other)
    return (turns + reserves[backward] + deficit) * pitch


def _derived(name, read, target=None, convert=None, **kwargs):
    """An editor for one modifier input, never another stored dimension."""
    def get(obj):
        mod = find_bolt_gn_modifier(obj)
        if mod is None:
            return 0.0
        return read(_dimensions(mod))

    def set_value(obj, value):
        d = _dimensions(find_bolt_gn_modifier(obj))
        d[target].value = convert(d, value)
        obj.update_tag()

    return bpy.props.FloatProperty(
        name=name, get=get, set=set_value if target else None,
        options={"SKIP_SAVE"}, precision=3, min=kwargs.pop("min", 0.0), **kwargs,
    )


def _editors():
    return {
        "forward_turns": _derived(
            "Forward Turns", lambda d: _turns(d)[0],
            "forward_height", lambda d, t: _height(d, t, False),
        ),
        "backward_turns": _derived(
            "Backward Turns", lambda d: _turns(d)[1],
            "backward_height", lambda d, t: _height(d, t, True),
        ),
        "end_length": _derived(
            "End Length", lambda d: d["pitch"].value * d["end_length_ratio"].value,
            "end_length_ratio", lambda d, length: min(MAX_END_RATIO, max(MIN_END_RATIO, length / d["pitch"].value)),
            subtype="DISTANCE", unit="LENGTH",
        ),
        "end_percent": _derived(
            "End Length (% of Pitch)", lambda d: d["end_length_ratio"].value * 100,
            "end_length_ratio", lambda d, percent: percent / 100,
            subtype="PERCENTAGE", min=MIN_END_RATIO * 100, max=MAX_END_RATIO * 100,
        ),
        "total_height": _derived("Total Height", _total, subtype="DISTANCE", unit="LENGTH"),
        "total_turns": _derived("Total Turns", lambda d: _turns(d)[2]),
    }


def _draw_dimension(box, obj, name, inp, key):
    split = box.split(factor=0.4)
    split.use_property_split = False
    label_row = split.row()
    label_row.alignment = "RIGHT"
    label_row.label(text=name)
    row = split.row(align=True)
    if key == "end_length_ratio":
        row.prop(obj, "bolt_gn_end_length", text="")
        row.prop(obj, "bolt_gn_end_percent", text="", slider=True)
        return row
    if key == "total_height":
        row.enabled = False
        row.prop(obj, "bolt_gn_total_height", text="")
        row.prop(obj, "bolt_gn_total_turns", text="T")
        return row
    row.prop(inp, "value", text="")
    if key == "forward_height":
        row.prop(obj, "bolt_gn_forward_turns", text="T")
    else:
        row.prop(obj, "bolt_gn_backward_turns", text="T")
    return row


def _draw_unit_scale_row(layout: bpy.types.UILayout, scene: bpy.types.Scene) -> None:
    """Draw Unit Scale as label + property field + Auto checkbox."""
    split = layout.split(factor=0.38)
    split.label(text="Unit Scale")
    right = split.row(align=False)
    sub = right.row(align=True)
    sub.enabled = not scene.bolt_gn_unit_scale_auto
    if scene.bolt_gn_unit_scale_auto:
        sub.prop(scene.unit_settings, "scale_length", text="")
    else:
        sub.prop(scene, "bolt_gn_unit_scale", text="")
    right.prop(scene, "bolt_gn_unit_scale_auto", text="Auto")


def _draw_preset_and_reset_bar(
    layout: bpy.types.UILayout,
    scene: bpy.types.Scene,
    obj: bpy.types.Object,
    mod: bpy.types.NodesModifier,
) -> dict:
    """Draw the shared Unit Scale + hierarchical Preset selector + Shank & Thread reset icon."""
    box = layout.box()
    _draw_unit_scale_row(box, scene)

    box.prop(obj, "bolt_gn_preset_category", text="Standard")

    row = box.row(align=True)
    row.prop(obj, "bolt_gn_preset", text="Preset")
    changed, thread = reset_targets(scene, obj, mod)
    if thread:
        row.operator(BOLT_GN_OT_reset_params.bl_idname, text="", icon="LOOP_BACK").key = ""
    return changed


def draw_modifier_header_bar(self, context):
    """Prepend Unit Scale + Preset + Reset controls directly inside the Modifiers tab."""
    obj = context.active_object
    mod = find_bolt_gn_modifier(obj)
    if mod is None:
        return
    _draw_preset_and_reset_bar(self.layout, context.scene, obj, mod)


class VIEW3D_PT_bolt_gn(Panel):
    """3D Viewport N-Panel for creating and tuning Bolt_GN objects."""

    bl_label = "Bolt_GN"
    bl_idname = "VIEW3D_PT_bolt_gn"
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "Bolt_GN"

    def draw(self, context):
        layout = self.layout
        scene = context.scene
        obj = context.active_object
        mod = find_bolt_gn_modifier(obj)

        add_row = layout.row(align=True)
        op_bolt = add_row.operator(BOLT_GN_OT_add_bolt.bl_idname, text="Add Bolt", icon="MOD_SCREW")
        op_bolt.model_type = "Bolt"
        op_nut = add_row.operator(BOLT_GN_OT_add_bolt.bl_idname, text="Add Nut", icon="MESH_TORUS")
        op_nut.model_type = "Nut"

        if mod is None:
            box = layout.box()
            _draw_unit_scale_row(box, scene)
            layout.label(text="Select a Bolt_GN object to edit.", icon="INFO")
            return

        changed = _draw_preset_and_reset_bar(layout, scene, obj, mod)

        # Determine active Model Type to hide irrelevant panels cleanly
        inputs = mod.properties.inputs
        id_map = get_socket_id_map(mod.node_group)
        mt_id = id_map.get("model_type")
        model_type = getattr(getattr(inputs, mt_id, None), "value", "Bolt") if mt_id else "Bolt"
        hidden_panels = {"Nut"} if model_type == "Bolt" else {"Bolt"}
        keys = {identifier: key for key, identifier in id_map.items()}

        layout.use_property_split = True
        layout.use_property_decorate = False

        current_box = None
        skip_panel = False
        for item in mod.node_group.interface.items_tree:
            if item.item_type == "PANEL":
                if item.name == "Shank & Thread":
                    cp_row = layout.row(align=True)
                    cp_row.operator(BOLT_GN_OT_copy_params.bl_idname, text="Copy Params", icon="COPYDOWN")
                    cp_row.operator(BOLT_GN_OT_paste_params.bl_idname, text="Paste Params", icon="PASTEDOWN")
                skip_panel = item.name in hidden_panels
                if skip_panel:
                    current_box = None
                else:
                    current_box = layout.box()
                    current_box.label(text=item.name)
            elif item.item_type == "SOCKET" and item.in_out == "INPUT":
                if skip_panel:
                    continue
                if item.name == THREAD_SEPARATOR:
                    current_box.separator(type="LINE")
                    continue
                if not mod.is_input_visible(item.identifier):
                    continue
                target = current_box if current_box is not None else layout
                inp = getattr(inputs, item.identifier, None)
                if inp is not None:
                    key = keys[item.identifier]
                    if key in ("forward_height", "backward_height", "end_length_ratio"):
                        row = _draw_dimension(target, obj, item.name, inp, key)
                    else:
                        row = target.row(align=True)
                        row.prop(inp, "value", text=item.name)
                    if key in changed:
                        row.operator(BOLT_GN_OT_reset_params.bl_idname, text="", icon="LOOP_BACK").key = key
                    if key == "shank_length":
                        _draw_dimension(target, obj, "Total Height", None, "total_height")
                    if key == "root_crest_ratio":
                        d = _dimensions(mod)
                        angle, tilt, _ = _profile(d)
                        if abs(angle - d["crest_angle"].value) > 1e-6 or abs(tilt - d["crest_tilt"].value) > 1e-6:
                            target.label(text=f"Limited: Angle {math.degrees(angle):.2f}°, Tilt {math.degrees(tilt):.2f}°", icon="INFO")


CLASSES = (VIEW3D_PT_bolt_gn,)


def register():
    for key, prop in _editors().items():
        setattr(bpy.types.Object, "bolt_gn_" + key, prop)
    for cls in CLASSES:
        bpy.utils.register_class(cls)
    bpy.types.DATA_PT_modifiers.prepend(draw_modifier_header_bar)


def unregister():
    bpy.types.DATA_PT_modifiers.remove(draw_modifier_header_bar)
    for cls in reversed(CLASSES):
        bpy.utils.unregister_class(cls)
    for key in _editors():
        delattr(bpy.types.Object, "bolt_gn_" + key)
