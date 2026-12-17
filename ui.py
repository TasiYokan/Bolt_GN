# SPDX-License-Identifier: GPL-3.0-or-later
"""UI panels for Bolt_GN: Modifiers header bar + 3D View N-Panel."""

import bpy
from bpy.types import Panel

from .nodes.main_tree import THREAD_SEPARATOR, get_socket_id_map
from .operators import BOLT_GN_OT_add_bolt, BOLT_GN_OT_reset_params, find_bolt_gn_modifier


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
) -> None:
    """Draw the shared Unit Scale + hierarchical Preset selector + Shank & Thread reset icon."""
    box = layout.box()
    _draw_unit_scale_row(box, scene)

    box.prop(obj, "bolt_gn_preset_category", text="Standard")

    row = box.row(align=True)
    row.prop(obj, "bolt_gn_preset", text="Preset")
    row.operator(BOLT_GN_OT_reset_params.bl_idname, text="", icon="LOOP_BACK")


def draw_modifier_header_bar(self, context):
    """Prepend Unit Scale + Preset + Reset controls directly inside the Modifiers tab."""
    obj = context.active_object
    if find_bolt_gn_modifier(obj) is None:
        return
    _draw_preset_and_reset_bar(self.layout, context.scene, obj)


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

        _draw_preset_and_reset_bar(layout, scene, obj)

        # Determine active Model Type to hide irrelevant panels cleanly
        inputs = mod.properties.inputs
        id_map = get_socket_id_map(mod.node_group)
        mt_id = id_map.get("model_type")
        model_type = getattr(getattr(inputs, mt_id, None), "value", "Bolt") if mt_id else "Bolt"
        hidden_panels = {"Nut"} if model_type == "Bolt" else {"Bolt Head", "Drive Bit"}

        is_bottle = getattr(obj, "bolt_gn_preset_category", "") == "BOTTLE"
        thread_height_id = id_map.get("thread_height")
        extra_height_id = id_map.get("extra_height")

        layout.use_property_split = True
        layout.use_property_decorate = False

        current_box = None
        skip_panel = False
        for item in mod.node_group.interface.items_tree:
            if item.item_type == "PANEL":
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
                if item.identifier == extra_height_id and not is_bottle:
                    continue
                target = current_box if current_box is not None else layout
                inp = getattr(inputs, item.identifier, None)
                if inp is not None:
                    if item.identifier == thread_height_id and is_bottle:
                        row = target.row(align=True)
                        row.enabled = False
                        row.prop(inp, "value", text=item.name)
                    else:
                        target.prop(inp, "value", text=item.name)


CLASSES = (VIEW3D_PT_bolt_gn,)


def register():
    for cls in CLASSES:
        bpy.utils.register_class(cls)
    bpy.types.DATA_PT_modifiers.prepend(draw_modifier_header_bar)


def unregister():
    bpy.types.DATA_PT_modifiers.remove(draw_modifier_header_bar)
    for cls in reversed(CLASSES):
        bpy.utils.unregister_class(cls)
