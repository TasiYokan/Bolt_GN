# SPDX-License-Identifier: GPL-3.0-or-later
"""Operators, unit-scale synchronization, and modifier helpers for Bolt_GN."""

from math import isclose

import bpy
from bpy.app.handlers import persistent
from bpy.props import BoolProperty, EnumProperty, FloatProperty, StringProperty
from bpy.types import Operator
from bpy_extras.object_utils import AddObjectHelper, object_data_add

from .nodes.main_tree import (
    MAIN_TREE_NAME,
    get_distance_socket_ids,
    get_or_create_main_tree,
    get_socket_id_map,
    upgrade_existing_main_tree,
)
from .presets import (
    COMMON_DEFAULTS,
    DEFAULT_CATEGORY_ID,
    PRESET_CATEGORIES,
    PRESETS,
    category_enum_items,
    default_end_length,
    get_category_default_preset,
    preset_enum_items_for_category,
)

MODIFIER_NAME = "Bolt_GN"
_MSGBUS_OWNER = object()
_EXCLUDED_COPY_PANELS = frozenset({"", "Bolt", "Nut"})
_COPIED_PARAMS: dict[str, object] | None = None


def find_bolt_gn_modifier(obj: bpy.types.Object | None) -> bpy.types.NodesModifier | None:
    """Return the first Bolt_GN Geometry Nodes modifier on obj, or None."""
    if obj is None or obj.type != "MESH":
        return None
    for mod in obj.modifiers:
        if mod.type == "NODES" and mod.node_group and mod.node_group.name.startswith(MAIN_TREE_NAME):
            return mod
    return None


def get_effective_unit_scale(scene: bpy.types.Scene | None) -> float:
    """Return active Bolt_GN unit scale (meters per Blender Unit)."""
    if scene is None:
        return 1.0
    if getattr(scene, "bolt_gn_unit_scale_auto", True):
        return max(float(scene.unit_settings.scale_length), 1e-6)
    return max(float(getattr(scene, "bolt_gn_unit_scale", 1.0)), 1e-6)


def set_modifier_inputs(mod: bpy.types.NodesModifier, values: dict[str, object]) -> None:
    """Write logical parameter keys into a Blender 5.x NodesModifier."""
    id_map = get_socket_id_map(mod.node_group)
    inputs = mod.properties.inputs
    for key, val in values.items():
        sock_id = id_map.get(key)
        if sock_id is None:
            continue
        inp = getattr(inputs, sock_id, None)
        if inp is not None:
            inp.value = val


def _get_modifier_model_type(mod: bpy.types.NodesModifier) -> str:
    id_map = get_socket_id_map(mod.node_group)
    mt_id = id_map.get("model_type")
    if mt_id is None:
        return "Bolt"
    return str(getattr(getattr(mod.properties.inputs, mt_id, None), "value", "Bolt"))


def _default_shank_dia_key(model_type: str, category: str) -> str:
    """Return 'minor_dia' for Bottle Bolt; 'major_dia' for all Nuts and Metric/Imperial Bolts."""
    return "minor_dia" if (model_type == "Bolt" and category == "BOTTLE") else "major_dia"


def get_preset_defaults(preset_id, model, scale, *, include_common=True):
    """Resolve model-specific dimensions once, in the modifier's Blender units."""
    preset = PRESETS[preset_id]
    dims = dict(preset["dimensions"])
    dims["end_length"] = dims["tip_chamfer"] = default_end_length(dims["pitch"])
    head, nut = dims.pop("head_size"), dims.pop("nut_size")
    dims["shell_dia"] = nut if model == "Nut" else head
    dims["forward_height"] = preset["nut_forward_height" if model == "Nut" else "bolt_forward_height"]
    dims["shank_dia"] = dims[_default_shank_dia_key(model, preset["category"])]
    if model == "Nut" and preset["category"] != "BOTTLE":
        dims["shank_length"] = 0.0
    defaults = dict(COMMON_DEFAULTS) if include_common else {"backward_height": COMMON_DEFAULTS["backward_height"]}
    defaults.update(preset["profile"])
    defaults.update({key: value / scale for key, value in dims.items()})
    return defaults


def apply_preset_to_modifier(
    obj: bpy.types.Object,
    mod: bpy.types.NodesModifier,
    preset_id: str,
    *,
    unit_scale: float = 1.0,
    include_common_defaults: bool = False,
    reset_types: bool = False,
    model_type: str | None = None,
) -> None:
    """Apply a preset's physical dimensions (scaled to BU) and dimensionless thread profile."""
    preset = PRESETS.get(preset_id)
    if preset is None:
        return
    scale = max(float(unit_scale), 1e-6)
    active_model_type = model_type if model_type is not None else _get_modifier_model_type(mod)
    payload = get_preset_defaults(preset_id, active_model_type, scale, include_common=include_common_defaults)
    if reset_types:
        for key in ("head_type", "nut_type"):
            payload[key] = COMMON_DEFAULTS[key]
    set_modifier_inputs(mod, payload)
    obj["bolt_gn_applied_scale"] = scale
    obj["_bolt_gn_last_model_type"] = active_model_type


def rescale_object_to_unit_scale(obj: bpy.types.Object, target_scale: float) -> bool:
    """Rescale all DISTANCE sockets on a Bolt_GN object from its applied scale to target_scale."""
    mod = find_bolt_gn_modifier(obj)
    if mod is None:
        return False
    target = max(float(target_scale), 1e-6)
    applied = max(float(obj.get("bolt_gn_applied_scale", 1.0)), 1e-6)
    if abs(applied - target) <= 1e-9:
        return False

    # Ensure node tree has up-to-date scale-invariant socket limits before scaling
    get_or_create_main_tree()

    ratio = applied / target
    inputs = mod.properties.inputs
    for sock_id in get_distance_socket_ids(mod.node_group):
        inp = getattr(inputs, sock_id, None)
        if inp is not None:
            inp.value = float(inp.value) * ratio

    obj["bolt_gn_applied_scale"] = target
    obj.update_tag()
    return True


def sync_scene_bolt_gn_scales(scene: bpy.types.Scene | None) -> None:
    """Sync all Bolt_GN objects in `scene` to the scene's effective Bolt_GN unit scale."""
    if scene is None:
        return
    target = get_effective_unit_scale(scene)
    for obj in scene.objects:
        rescale_object_to_unit_scale(obj, target)


def _on_unit_scale_update(scene: bpy.types.Scene, context: bpy.types.Context) -> None:
    if scene.get("_bolt_gn_suppress_scale_update"):
        return
    sync_scene_bolt_gn_scales(scene)


def _on_unit_scale_auto_update(scene: bpy.types.Scene, context: bpy.types.Context) -> None:
    if not scene.bolt_gn_unit_scale_auto:
        # Initialize manual input with current world unit scale so it doesn't jump
        scene["_bolt_gn_suppress_scale_update"] = True
        try:
            scene.bolt_gn_unit_scale = max(float(scene.unit_settings.scale_length), 1e-6)
        finally:
            del scene["_bolt_gn_suppress_scale_update"]
    sync_scene_bolt_gn_scales(scene)


def _on_scene_world_scale_changed() -> None:
    """msgbus callback triggered when scene.unit_settings.scale_length changes in Blender UI."""
    for scene in bpy.data.scenes:
        if getattr(scene, "bolt_gn_unit_scale_auto", True):
            sync_scene_bolt_gn_scales(scene)


def _subscribe_world_unit_scale() -> None:
    bpy.msgbus.clear_by_owner(_MSGBUS_OWNER)
    bpy.msgbus.subscribe_rna(
        key=(bpy.types.UnitSettings, "scale_length"),
        owner=_MSGBUS_OWNER,
        args=(),
        notify=_on_scene_world_scale_changed,
    )


@persistent
def _on_load_post(_dummy) -> None:
    _subscribe_world_unit_scale()
    upgrade_existing_main_tree()


def _sync_model_diameters(depsgraph) -> None:
    """Switch shell defaults and follow the live major/minor diameter for the shank."""
    for update in depsgraph.updates:
        obj = getattr(update.id, "original", None)
        if not isinstance(obj, bpy.types.Object):
            continue
        mod = find_bolt_gn_modifier(obj)
        if mod is None:
            continue
        cur_mt = _get_modifier_model_type(mod)
        prev_mt = obj.get("_bolt_gn_last_model_type")
        if prev_mt == cur_mt:
            continue
        obj["_bolt_gn_last_model_type"] = cur_mt
        if prev_mt is None:
            continue
        id_map = get_socket_id_map(mod.node_group)
        cat = getattr(obj, "bolt_gn_preset_category", DEFAULT_CATEGORY_ID)
        src_id = id_map.get(_default_shank_dia_key(cur_mt, cat))
        defaults = get_preset_defaults(obj.bolt_gn_preset, cur_mt, obj["bolt_gn_applied_scale"])
        set_modifier_inputs(mod, {
            "shank_dia": getattr(mod.properties.inputs, src_id).value,
            "shell_dia": defaults["shell_dia"],
        })
        obj.update_tag()


@persistent
def _on_depsgraph_update(scene: bpy.types.Scene, depsgraph) -> None:
    """Sync model diameters and world unit scale when Auto is enabled."""
    _sync_model_diameters(depsgraph)
    if not getattr(scene, "bolt_gn_unit_scale_auto", True):
        return
    cur = max(float(scene.unit_settings.scale_length), 1e-6)
    last = scene.get("_bolt_gn_last_world_scale")
    if last is not None and abs(float(last) - cur) <= 1e-9:
        return
    scene["_bolt_gn_last_world_scale"] = cur
    sync_scene_bolt_gn_scales(scene)


def _object_preset_enum_items(obj: bpy.types.Object | None, _context) -> list[tuple[str, str, str]]:
    cat_id = getattr(obj, "bolt_gn_preset_category", DEFAULT_CATEGORY_ID) if obj is not None else DEFAULT_CATEGORY_ID
    return preset_enum_items_for_category(cat_id)


def _op_preset_enum_items(op, _context) -> list[tuple[str, str, str]]:
    cat_id = getattr(op, "preset_category", DEFAULT_CATEGORY_ID) if op is not None else DEFAULT_CATEGORY_ID
    return preset_enum_items_for_category(cat_id)


def _on_category_update(obj: bpy.types.Object, context: bpy.types.Context) -> None:
    """Called when the user switches Standard category on a Bolt_GN object."""
    if obj.get("_bolt_gn_suppress_preset_update"):
        return
    default_preset = get_category_default_preset(obj.bolt_gn_preset_category)
    obj["_bolt_gn_suppress_preset_update"] = True
    try:
        obj.bolt_gn_preset = default_preset
    finally:
        del obj["_bolt_gn_suppress_preset_update"]

    mod = find_bolt_gn_modifier(obj)
    if mod is None:
        return
    scale = get_effective_unit_scale(context.scene if context else bpy.context.scene)
    apply_preset_to_modifier(
        obj,
        mod,
        default_preset,
        unit_scale=scale,
        include_common_defaults=False,
        reset_types=True,
    )
    obj.update_tag()


def _on_preset_update(obj: bpy.types.Object, context: bpy.types.Context) -> None:
    """Called when the user picks a new preset in the Modifiers or N-Panel UI."""
    if obj.get("_bolt_gn_suppress_preset_update"):
        return
    mod = find_bolt_gn_modifier(obj)
    if mod is None:
        return
    scale = get_effective_unit_scale(context.scene if context else bpy.context.scene)
    apply_preset_to_modifier(
        obj,
        mod,
        obj.bolt_gn_preset,
        unit_scale=scale,
        include_common_defaults=False,
    )
    obj.update_tag()


def _on_op_category_update(op, _context) -> None:
    """Select the first recommended preset when switching Standard."""
    cat = PRESET_CATEGORIES.get(op.preset_category)
    if cat is None:
        return
    op.preset = cat["default_preset"]


class BOLT_GN_OT_add_bolt(Operator, AddObjectHelper):
    """Add a procedural Geometry Nodes bolt or nut (pure-quad, non-destructive)"""

    bl_idname = "mesh.bolt_gn_add"
    bl_label = "Bolt_GN Bolt / Nut"
    bl_options = {"REGISTER", "UNDO"}

    preset_category: EnumProperty(
        name="Standard",
        description="Thread standard family (Metric ISO, Imperial UNC/UNF, or Bottle Neck)",
        items=category_enum_items(),
        default=DEFAULT_CATEGORY_ID,
        update=_on_op_category_update,
    )
    preset: EnumProperty(
        name="Preset",
        description="Standard thread preset (fills standard dimensions and thread profile)",
        items=_op_preset_enum_items,
    )
    model_type: EnumProperty(
        name="Model Type",
        items=[
            ("Bolt", "Bolt", "Procedural Bolt"),
            ("Nut", "Nut", "Procedural Nut"),
        ],
        default="Bolt",
    )
    head_type: EnumProperty(
        name="Head Type",
        items=[
            ("Hex", "Hex", "Hexagonal / N-sided head"),
            ("Cap", "Cap", "Cylindrical socket cap head"),
            ("Dome", "Dome", "Domed button head"),
            ("Countersink", "Countersink", "Conical countersunk head"),
            ("12-Point", "12-Point", "12-point bi-hex flange head"),
            ("None", "None", "Headless stud / threaded rod"),
        ],
        default=COMMON_DEFAULTS["head_type"],
    )
    bit_type: EnumProperty(
        name="Bit Type",
        items=[
            ("None", "None", "Solid top face"),
            ("Allen", "Allen", "6-sided Allen hex recess"),
            ("Torx", "Torx", "6-lobe ISO 10664 hexalobular recess"),
            ("Phillips", "Phillips", "4-wing Phillips cross recess"),
            ("Robertson", "Robertson", "4-sided square recess"),
            ("N-Sided", "N-Sided", "Variable-sided polygon recess"),
            ("Star", "Star", "6-point star recess"),
            ("Double Square", "Double Square", "8-point double-square recess"),
            ("Double Hex", "Double Hex", "12-point double-hex recess"),
            ("XZN", "XZN", "12-point triple-square XZN recess"),
            ("12-Spline", "12-Spline", "12-spline recess"),
        ],
        default="None",
    )
    nut_type: EnumProperty(
        name="Nut Type",
        items=[
            ("Hex", "Hex", "Standard hex / N-sided nut"),
            ("Lock", "Lock (Nyloc)", "Lock nut with nylon insert ring"),
            ("12-Point", "12-Point", "12-point flange nut"),
            ("Cylinder", "Cylinder", "Open-through cylindrical nut / threaded sleeve"),
            ("Cap", "Cap", "Closed-top cylindrical cap nut / bottle cap"),
        ],
        default=COMMON_DEFAULTS["nut_type"],
    )

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True
        layout.use_property_decorate = False
        layout.prop(self, "preset_category")
        layout.prop(self, "preset")
        layout.prop(self, "model_type")
        if self.model_type == "Bolt":
            layout.prop(self, "head_type")
            if self.head_type != "None":
                layout.prop(self, "bit_type")
        else:
            layout.prop(self, "nut_type")
        layout.separator()
        layout.prop(self, "align")
        layout.prop(self, "location")
        layout.prop(self, "rotation")

    def execute(self, context):
        tree = get_or_create_main_tree()
        unit_scale = get_effective_unit_scale(context.scene)

        if not self.properties.is_property_set("preset"):
            self.preset = get_category_default_preset(self.preset_category)
        preset_id = self.preset if self.preset in PRESETS else get_category_default_preset(self.preset_category)

        name = "Bolt_GN_Nut" if self.model_type == "Nut" else "Bolt_GN_Bolt"
        mesh = bpy.data.meshes.new(name=name)
        obj = object_data_add(context, mesh, operator=self)

        mod = obj.modifiers.new(name=MODIFIER_NAME, type="NODES")
        mod.node_group = tree

        obj["_bolt_gn_suppress_preset_update"] = True
        try:
            obj.bolt_gn_preset_category = self.preset_category
            obj.bolt_gn_preset = preset_id
        finally:
            del obj["_bolt_gn_suppress_preset_update"]

        apply_preset_to_modifier(
            obj,
            mod,
            preset_id,
            unit_scale=unit_scale,
            include_common_defaults=True,
            model_type=self.model_type,
        )
        set_modifier_inputs(
            mod,
            {
                "model_type": self.model_type,
                "head_type": self.head_type,
                "bit_type": "None" if self.head_type == "None" else self.bit_type,
                "nut_type": self.nut_type,
            },
        )
        obj.update_tag()
        return {"FINISHED"}


def reset_targets(scene, obj, mod):
    """Return changed sockets and their defaults, with panel scope from the GN interface."""
    defaults = get_preset_defaults(obj.bolt_gn_preset, _get_modifier_model_type(mod), get_effective_unit_scale(scene))
    ids = get_socket_id_map(mod.node_group)
    changed, thread = {}, {}
    for key, default in defaults.items():
        value = getattr(mod.properties.inputs, ids[key]).value
        if value == default or (isinstance(default, float) and isclose(value, default, rel_tol=1e-6, abs_tol=1e-10)):
            continue
        changed[key] = default
    by_id = {ids[k]: k for k in changed}
    for socket in mod.node_group.interface.items_tree:
        if socket.item_type == "SOCKET" and socket.identifier in by_id and socket.parent.name == "Shank & Thread":
            key = by_id[socket.identifier]
            thread[key] = changed[key]
    return changed, thread


def _copyable_sockets(tree: bpy.types.GeometryNodeTree) -> list[tuple[str, str, bool]]:
    """Return (logical_key, socket_id, is_distance) for sockets outside Bolt/Nut panels."""
    id_to_key = {ident: key for key, ident in get_socket_id_map(tree).items()}
    result: list[tuple[str, str, bool]] = []
    for item in tree.interface.items_tree:
        if item.item_type != "SOCKET" or item.in_out != "INPUT":
            continue
        parent_name = item.parent.name if item.parent is not None else ""
        if parent_name in _EXCLUDED_COPY_PANELS:
            continue
        key = id_to_key.get(item.identifier)
        if key is not None:
            result.append((key, item.identifier, getattr(item, "subtype", None) == "DISTANCE"))
    return result


class BOLT_GN_OT_copy_params(Operator):
    """Copy Shank & Thread and Topology & Shading parameters from the active Bolt_GN object"""

    bl_idname = "bolt_gn.copy_params"
    bl_label = "Copy Params"
    bl_description = "Copy all parameters except Bolt/Nut settings from the active object"

    @classmethod
    def poll(cls, context):
        return find_bolt_gn_modifier(context.active_object) is not None

    def execute(self, context):
        global _COPIED_PARAMS
        obj = context.active_object
        mod = find_bolt_gn_modifier(obj)
        scale = get_effective_unit_scale(context.scene)
        inputs = mod.properties.inputs
        values: dict[str, object] = {}
        distances: set[str] = set()
        for key, sock_id, is_dist in _copyable_sockets(mod.node_group):
            val = getattr(inputs, sock_id).value
            values[key] = float(val) * scale if is_dist else val
            if is_dist:
                distances.add(key)
        _COPIED_PARAMS = {
            "values": values,
            "distances": distances,
            "category": obj.bolt_gn_preset_category,
            "preset": obj.bolt_gn_preset,
        }
        self.report({"INFO"}, f"Copied {len(values)} parameters")
        return {"FINISHED"}


class BOLT_GN_OT_paste_params(Operator):
    """Paste copied Shank & Thread and Topology & Shading parameters onto the active Bolt_GN object"""

    bl_idname = "bolt_gn.paste_params"
    bl_label = "Paste Params"
    bl_description = "Paste copied parameters (excluding Bolt/Nut settings) onto the active object"
    bl_options = {"UNDO"}

    @classmethod
    def poll(cls, context):
        return _COPIED_PARAMS is not None and find_bolt_gn_modifier(context.active_object) is not None

    def execute(self, context):
        obj = context.active_object
        mod = find_bolt_gn_modifier(obj)
        scale = get_effective_unit_scale(context.scene)
        distances = _COPIED_PARAMS["distances"]
        payload = {
            key: (val / scale if key in distances else val)
            for key, val in _COPIED_PARAMS["values"].items()
        }
        obj["_bolt_gn_suppress_preset_update"] = True
        try:
            obj.bolt_gn_preset_category = _COPIED_PARAMS["category"]
            obj.bolt_gn_preset = _COPIED_PARAMS["preset"]
        finally:
            del obj["_bolt_gn_suppress_preset_update"]
        set_modifier_inputs(mod, payload)
        obj["bolt_gn_applied_scale"] = scale
        obj.update_tag()
        self.report({"INFO"}, f"Pasted {len(payload)} parameters")
        return {"FINISHED"}


class BOLT_GN_OT_reset_params(Operator):
    """Reset one parameter or the Shank & Thread panel"""

    bl_idname = "bolt_gn.reset_params"
    bl_label = "Reset Shank & Thread"
    bl_options = {"UNDO"}
    key: StringProperty(options={"HIDDEN", "SKIP_SAVE"})

    @classmethod
    def description(cls, context, properties):
        return "Reset to preset default" if properties.key else "Reset Shank & Thread to preset defaults"

    @classmethod
    def poll(cls, context):
        return find_bolt_gn_modifier(context.active_object) is not None

    def execute(self, context):
        obj = context.active_object
        mod = find_bolt_gn_modifier(obj)
        changed, thread = reset_targets(context.scene, obj, mod)
        if self.key and self.key not in changed:
            return {"CANCELLED"}
        set_modifier_inputs(mod, {self.key: changed[self.key]} if self.key else thread)
        obj.update_tag()
        return {"FINISHED"}


def menu_func_add(self, context):
    self.layout.operator(BOLT_GN_OT_add_bolt.bl_idname, text="Bolt_GN (Geometry Nodes)", icon="MOD_SCREW")


CLASSES = (
    BOLT_GN_OT_add_bolt,
    BOLT_GN_OT_copy_params,
    BOLT_GN_OT_paste_params,
    BOLT_GN_OT_reset_params,
)


def register():
    bpy.types.Scene.bolt_gn_unit_scale_auto = BoolProperty(
        name="Auto",
        description="Automatically follow Scene Unit Scale (disables manual Unit Scale input)",
        default=False,
        update=_on_unit_scale_auto_update,
    )
    bpy.types.Scene.bolt_gn_unit_scale = FloatProperty(
        name="Unit Scale",
        description="Meters per Blender Unit used to size Bolt_GN geometry (e.g. 1.0=m, 0.01=cm, 0.001=mm)",
        default=0.01,
        min=1e-5,
        max=1e4,
        soft_min=0.001,
        soft_max=10.0,
        precision=4,
        step=1,
        update=_on_unit_scale_update,
    )
    bpy.types.Object.bolt_gn_preset_category = EnumProperty(
        name="Standard",
        description="Thread standard family (Metric ISO, Imperial UNC/UNF, or Bottle Neck)",
        items=category_enum_items(),
        default=DEFAULT_CATEGORY_ID,
        update=_on_category_update,
    )
    bpy.types.Object.bolt_gn_preset = EnumProperty(
        name="Preset",
        description="Standard thread preset (fills standard dimensions and thread profile; freely editable afterwards)",
        items=_object_preset_enum_items,
        update=_on_preset_update,
    )
    for cls in CLASSES:
        bpy.utils.register_class(cls)
    bpy.types.VIEW3D_MT_mesh_add.append(menu_func_add)
    _subscribe_world_unit_scale()
    if _on_load_post not in bpy.app.handlers.load_post:
        bpy.app.handlers.load_post.append(_on_load_post)
    if _on_depsgraph_update not in bpy.app.handlers.depsgraph_update_post:
        bpy.app.handlers.depsgraph_update_post.append(_on_depsgraph_update)
    if hasattr(bpy.data, "node_groups"):
        upgrade_existing_main_tree()


def unregister():
    bpy.msgbus.clear_by_owner(_MSGBUS_OWNER)
    if _on_depsgraph_update in bpy.app.handlers.depsgraph_update_post:
        bpy.app.handlers.depsgraph_update_post.remove(_on_depsgraph_update)
    if _on_load_post in bpy.app.handlers.load_post:
        bpy.app.handlers.load_post.remove(_on_load_post)
    bpy.types.VIEW3D_MT_mesh_add.remove(menu_func_add)
    for cls in reversed(CLASSES):
        bpy.utils.unregister_class(cls)
    for prop_owner, prop_name in (
        (bpy.types.Object, "bolt_gn_preset"),
        (bpy.types.Object, "bolt_gn_preset_category"),
        (bpy.types.Scene, "bolt_gn_unit_scale"),
        (bpy.types.Scene, "bolt_gn_unit_scale_auto"),
    ):
        if hasattr(prop_owner, prop_name):
            delattr(prop_owner, prop_name)
