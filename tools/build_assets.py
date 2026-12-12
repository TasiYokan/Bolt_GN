# SPDX-License-Identifier: GPL-3.0-or-later
"""Offline asset builder: generates assets/bolt_nodes.blend from nodes/*.py.

Usage:
    blender --background --factory-startup --python tools/build_assets.py
"""

from pathlib import Path
import sys
import time
import bpy

ADDON_ROOT = Path(__file__).resolve().parent.parent
if str(ADDON_ROOT.parent) not in sys.path:
    sys.path.insert(0, str(ADDON_ROOT.parent))

# Support running regardless of whether the addon folder is named Bolt_GN or anything else
import importlib.util

spec = importlib.util.spec_from_file_location(
    "bolt_gn_build_pkg",
    ADDON_ROOT / "__init__.py",
    submodule_search_locations=[str(ADDON_ROOT)],
)
pkg = importlib.util.module_from_spec(spec)
sys.modules["bolt_gn_build_pkg"] = pkg
spec.loader.exec_module(pkg)

from bolt_gn_build_pkg.nodes.main_tree import ASSET_BLEND_PATH, build_main_tree


def _collect_referenced_node_groups(root: bpy.types.NodeTree) -> set[bpy.types.ID]:
    """Recursively collect root and every nested GeometryNodeGroup datablock."""
    collected: set[bpy.types.ID] = set()
    stack = [root]
    while stack:
        tree = stack.pop()
        if tree in collected:
            continue
        collected.add(tree)
        for node in tree.nodes:
            sub = getattr(node, "node_tree", None)
            if sub is not None and sub not in collected:
                stack.append(sub)
    return collected


def main() -> None:
    t0 = time.perf_counter()
    main_tree = build_main_tree()
    t1 = time.perf_counter()

    datablocks = _collect_referenced_node_groups(main_tree)
    ASSET_BLEND_PATH.parent.mkdir(parents=True, exist_ok=True)
    bpy.data.libraries.write(str(ASSET_BLEND_PATH), datablocks, compress=True)
    t2 = time.perf_counter()

    total_nodes = sum(len(ng.nodes) for ng in datablocks)
    total_links = sum(len(ng.links) for ng in datablocks)
    size_kb = ASSET_BLEND_PATH.stat().st_size / 1024.0

    print(f"Wrote {ASSET_BLEND_PATH} ({size_kb:.1f} KB)")
    print(
        f"Groups: {len(datablocks)}, Nodes: {total_nodes}, Links: {total_links} "
        f"(build: {(t1 - t0) * 1000:.1f} ms, write: {(t2 - t1) * 1000:.1f} ms)"
    )
    for ng in sorted(datablocks, key=lambda g: g.name):
        print(f"  - {ng.name}: {len(ng.nodes)} nodes, {len(ng.links)} links")


if __name__ == "__main__":
    main()
