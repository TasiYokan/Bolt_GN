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
from .presets import MIN_END_RATIO, MAX_END_RATIO, reserved_turns, thread_profile


def _dimensions(mod):
    ids = get_socket_id_map(mod.node_group)
    inputs = mod.properties.inputs
    return {key: getattr(inputs, ids[key]) for key in (
        "pitch", "forward_height", "backward_height", "shank_length",
        "end_length_ratio", "major_dia", "minor_dia", "crest_angle", "crest_tilt", "root_crest_ratio",
    )}


def _profile(d):
    return thread_profile(
        d["major_dia"].value, d["minor_dia"].value, d["pitch"].value,
        d["crest_angle"].value, d["crest_tilt"].value, d["root_crest_ratio"].value,
    )


def _overhead(d):
    return d["shank_length"].value + d["pitch"].value * reserved_turns(_profile(d)[2], d["end_length_ratio"].value)


def _total(d):
    return d["forward_height"].value + d["backward_height"].value


def _nominal_turns(d, height):
    return max(0.0, (height - _overhead(d)) / d["pitch"].value)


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
            "Forward Turns", lambda d: _nominal_turns(d, d["forward_height"].value),
            "forward_height", lambda d, t: _overhead(d) + t * d["pitch"].value,
        ),
        "backward_turns": _derived(
            "Backward Turns", lambda d: d["backward_height"].value / d["pitch"].value,
            "backward_height", lambda d, t: t * d["pitch"].value,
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
        "total_turns": _derived("Total Turns", lambda d: _nominal_turns(d, _total(d))),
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
