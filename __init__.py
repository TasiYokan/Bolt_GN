# SPDX-License-Identifier: GPL-3.0-or-later
"""Bolt_GN: Non-destructive pure-quad Geometry Nodes bolts and nuts for Blender 5.x."""

if "operators" in locals():
    import importlib
    from .nodes import bits, builder, heads, main_tree, nuts, quad_cap, thread

    for _mod in (builder, quad_cap, thread, heads, bits, nuts, main_tree, presets, operators, ui):
        importlib.reload(_mod)
else:
    from .nodes import bits, builder, heads, main_tree, nuts, quad_cap, thread
    from . import operators, presets, ui


def register():
    operators.register()
    ui.register()


def unregister():
    ui.unregister()
    operators.unregister()
