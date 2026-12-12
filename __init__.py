# SPDX-License-Identifier: GPL-3.0-or-later
"""Bolt_GN: Non-destructive pure-quad Geometry Nodes bolts and nuts for Blender 5.x."""

if "operators" in locals():
    import importlib

    importlib.reload(presets)
    importlib.reload(operators)
    importlib.reload(ui)
else:
    from . import operators, presets, ui


def register():
    operators.register()
    ui.register()


def unregister():
    ui.unregister()
    operators.unregister()
