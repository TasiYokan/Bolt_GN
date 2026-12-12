# SPDX-License-Identifier: GPL-3.0-or-later
"""Thin helper wrapper for constructing Blender 5.x Geometry Nodes trees cleanly."""

import bpy


def _find_input(node: bpy.types.Node, name: str) -> bpy.types.NodeSocket:
    """Find the first enabled input socket matching name (handles typed hidden sockets)."""
    for sock in node.inputs:
        if sock.name == name and sock.enabled:
            return sock
    return node.inputs[name]


def _find_output(node: bpy.types.Node, name: str) -> bpy.types.NodeSocket:
    """Find the first enabled output socket matching name."""
    for sock in node.outputs:
        if sock.name == name and sock.enabled:
            return sock
    return node.outputs[name]


class NodeBuilder:
    """Minimal fluent builder around a GeometryNodeTree."""

    def __init__(self, tree: bpy.types.GeometryNodeTree):
        self.tree = tree
        self.nodes = tree.nodes
        self.links = tree.links
        self.interface = tree.interface
        self.nodes.clear()
        self.interface.clear()

        self.group_in = self.nodes.new("NodeGroupInput")
        self.group_in.location = (-800, 0)
        self.group_out = self.nodes.new("NodeGroupOutput")
        self.group_out.location = (800, 0)

        self._cursor_x = -400
        self._cursor_y = 0
        self.input_sockets: dict[str, bpy.types.NodeTreeInterfaceSocket] = {}

    def _place(self, node: bpy.types.Node) -> bpy.types.Node:
        node.location = (self._cursor_x, self._cursor_y)
        self._cursor_x += 180
        if self._cursor_x > 600:
            self._cursor_x = -400
            self._cursor_y -= 240
        return node

    # ------------------------------------------------------------------
    # Interface declarations
    # ------------------------------------------------------------------
    def panel(self, name: str, closed: bool = False, description: str = ""):
        return self.interface.new_panel(
            name, description=description, default_closed=closed
        )

    def in_socket(
        self,
        name: str,
        socket_type: str,
        *,
        default=None,
        min_val=None,
        max_val=None,
        subtype: str | None = None,
        panel=None,
        description: str = "",
        key: str | None = None,
    ) -> bpy.types.NodeSocket:
        sock = self.interface.new_socket(
            name=name,
            in_out="INPUT",
            socket_type=socket_type,
            parent=panel,
            description=description,
        )
        if subtype is not None and hasattr(sock, "subtype"):
            sock.subtype = subtype
        if min_val is not None and hasattr(sock, "min_value"):
            sock.min_value = min_val
        if max_val is not None and hasattr(sock, "max_value"):
            sock.max_value = max_val
        if default is not None and socket_type != "NodeSocketMenu":
            sock.default_value = default
        self.input_sockets[key or name] = sock
        return self.group_in.outputs[sock.identifier]

    def out_socket(self, name: str, socket_type: str) -> bpy.types.NodeSocket:
        sock = self.interface.new_socket(
            name=name,
            in_out="OUTPUT",
            socket_type=socket_type,
        )
        return self.group_out.inputs[sock.identifier]

    # ------------------------------------------------------------------
    # Core node & link helpers
    # ------------------------------------------------------------------
    def add(self, bl_idname: str, **attrs) -> bpy.types.Node:
        node = self._place(self.nodes.new(bl_idname))
        for k, v in attrs.items():
            setattr(node, k, v)
        return node

    def bind(self, target: bpy.types.NodeSocket, value):
        if value is None:
            return
        if isinstance(value, bpy.types.NodeSocket):
            self.links.new(value, target)
        else:
            target.default_value = value

    def link(self, src: bpy.types.NodeSocket, dst: bpy.types.NodeSocket):
        self.links.new(src, dst)
        return dst

    # ------------------------------------------------------------------
    # Scalar & Integer Math
    # ------------------------------------------------------------------
    def math(self, op: str, a, b=None, c=None, clamp: bool = False):
        node = self.add("ShaderNodeMath", operation=op, use_clamp=clamp)
        self.bind(node.inputs[0], a)
        if b is not None:
            self.bind(node.inputs[1], b)
        if c is not None:
            self.bind(node.inputs[2], c)
        return node.outputs[0]

    def imath(self, op: str, a, b=None, c=None):
        node = self.add("FunctionNodeIntegerMath", operation=op)
        self.bind(node.inputs[0], a)
        if b is not None:
            self.bind(node.inputs[1], b)
        if c is not None:
            self.bind(node.inputs[2], c)
        return node.outputs[0]

    def clamp(self, val, mn, mx):
        node = self.add("ShaderNodeClamp")
        self.bind(node.inputs["Value"], val)
        self.bind(node.inputs["Min"], mn)
        self.bind(node.inputs["Max"], mx)
        return node.outputs["Result"]

    def mix(self, factor, a, b, data_type: str = "FLOAT", clamp_factor: bool = True):
        node = self.add("ShaderNodeMix", data_type=data_type, clamp_factor=clamp_factor)
        self.bind(_find_input(node, "Factor"), factor)
        self.bind(_find_input(node, "A"), a)
        self.bind(_find_input(node, "B"), b)
        return _find_output(node, "Result")

    def cmp(self, op: str, a, b, data_type: str = "FLOAT"):
        node = self.add("FunctionNodeCompare", data_type=data_type, operation=op)
        self.bind(_find_input(node, "A"), a)
        self.bind(_find_input(node, "B"), b)
        return node.outputs["Result"]

    def bmath(self, op: str, a, b=None):
        node = self.add("FunctionNodeBooleanMath", operation=op)
        self.bind(node.inputs[0], a)
        if b is not None:
            self.bind(node.inputs[1], b)
        return node.outputs[0]

    def switch(self, cond, false_val, true_val, input_type: str = "FLOAT"):
        node = self.add("GeometryNodeSwitch", input_type=input_type)
        self.bind(node.inputs["Switch"], cond)
        self.bind(_find_input(node, "False"), false_val)
        self.bind(_find_input(node, "True"), true_val)
        return _find_output(node, "Output")

    def menu_switch(
        self,
        menu_socket: bpy.types.NodeSocket,
        items: list[tuple[str, object]],
        data_type: str = "GEOMETRY",
        default_item: str | None = None,
        interface_socket=None,
    ):
        node = self.add("GeometryNodeMenuSwitch", data_type=data_type)
        node.enum_items.clear()
        for label, _ in items:
            node.enum_items.new(label)
        self.bind(node.inputs[0], menu_socket)
        for idx, (_, val) in enumerate(items):
            self.bind(node.inputs[idx + 1], val)
        if interface_socket is not None and default_item is not None:
            interface_socket.default_value = default_item
        return node.outputs[0]

    def index_switch(
        self, index_socket, items: list, data_type: str = "FLOAT"
    ):
        node = self.add("GeometryNodeIndexSwitch", data_type=data_type)
        node.index_switch_items.clear()
        for _ in items:
            node.index_switch_items.new()
        self.bind(node.inputs["Index"], index_socket)
        for idx, val in enumerate(items):
            self.bind(node.inputs[idx + 1], val)
        return node.outputs[0]

    # ------------------------------------------------------------------
    # Vector & Field inputs
    # ------------------------------------------------------------------
    def index(self):
        return self.add("GeometryNodeInputIndex").outputs["Index"]

    def position(self):
        return self.add("GeometryNodeInputPosition").outputs["Position"]

    def combine_xyz(self, x, y, z):
        node = self.add("ShaderNodeCombineXYZ")
        self.bind(node.inputs["X"], x)
        self.bind(node.inputs["Y"], y)
        self.bind(node.inputs["Z"], z)
        return node.outputs["Vector"]

    def separate_xyz(self, vec):
        node = self.add("ShaderNodeSeparateXYZ")
        self.bind(node.inputs["Vector"], vec)
        return node.outputs["X"], node.outputs["Y"], node.outputs["Z"]

    # ------------------------------------------------------------------
    # Geometry operations
    # ------------------------------------------------------------------
    def grid(self, size_x, size_y, verts_x, verts_y):
        node = self.add("GeometryNodeMeshGrid")
        self.bind(node.inputs["Size X"], size_x)
        self.bind(node.inputs["Size Y"], size_y)
        self.bind(node.inputs["Vertices X"], verts_x)
        self.bind(node.inputs["Vertices Y"], verts_y)
        return node.outputs["Mesh"]

    def set_pos(self, geo, pos=None, offset=None, selection=None):
        node = self.add("GeometryNodeSetPosition")
        self.bind(node.inputs["Geometry"], geo)
        self.bind(node.inputs["Selection"], selection)
        self.bind(node.inputs["Position"], pos)
        self.bind(node.inputs["Offset"], offset)
        return node.outputs["Geometry"]

    def join(self, *geos):
        node = self.add("GeometryNodeJoinGeometry")
        inp = node.inputs["Geometry"]
        for g in geos:
            if g is not None:
                self.links.new(g, inp)
        return node.outputs["Geometry"]

    def merge(self, geo, dist, selection=None):
        node = self.add("GeometryNodeMergeByDistance")
        self.bind(node.inputs["Geometry"], geo)
        self.bind(node.inputs["Selection"], selection)
        self.bind(node.inputs["Distance"], dist)
        return node.outputs["Geometry"]

    def flip_faces(self, geo, selection=None):
        node = self.add("GeometryNodeFlipFaces")
        self.bind(node.inputs["Mesh"], geo)
        self.bind(node.inputs["Selection"], selection)
        return node.outputs["Mesh"]

    def transform(self, geo, translation=None, rotation=None, scale=None):
        node = self.add("GeometryNodeTransform")
        self.bind(node.inputs["Geometry"], geo)
        self.bind(node.inputs["Translation"], translation)
        self.bind(node.inputs["Rotation"], rotation)
        self.bind(node.inputs["Scale"], scale)
        return node.outputs["Geometry"]

    def set_shade_smooth(self, geo, smooth=True, selection=None, domain: str = "FACE"):
        node = self.add("GeometryNodeSetShadeSmooth", domain=domain)
        self.bind(node.inputs["Mesh"], geo)
        self.bind(node.inputs["Selection"], selection)
        self.bind(node.inputs["Shade Smooth"], smooth)
        return node.outputs["Mesh"]

    def edge_angle(self):
        return self.add("GeometryNodeInputMeshEdgeAngle").outputs["Unsigned Angle"]

    def group(self, node_group: bpy.types.NodeTree, **inputs):
        node = self.add("GeometryNodeGroup", node_tree=node_group)
        for name, val in inputs.items():
            self.bind(_find_input(node, name), val)
        return node
