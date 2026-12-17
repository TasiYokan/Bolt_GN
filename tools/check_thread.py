"""Run with blender -b --factory-startup --python-exit-code 1 -P tools/check_thread.py."""

import importlib
import math
from pathlib import Path
import sys

import bmesh
import bpy
from mathutils.bvhtree import BVHTree


def check_mesh(obj):
    evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
    mesh = bmesh.new()
    mesh.from_mesh(evaluated.data)
    try:
        assert mesh.faces
        mesh.faces.ensure_lookup_table()
        bounds = BVHTree.FromBMesh(mesh)
        intersections = [
            mesh.faces[first] for first, second in bounds.overlap(bounds)
            if first < second and set(mesh.faces[first].verts).isdisjoint(mesh.faces[second].verts)
        ]
        defects = {
            "intersection": intersections,
            "open": [edge for edge in mesh.edges if not edge.is_manifold],
            "winding": [edge for edge in mesh.edges if edge.is_manifold and not edge.is_contiguous],
            "nonquad": [face for face in mesh.faces if len(face.verts) != 4],
            "degenerate": [face for face in mesh.faces if not face.calc_area()],
            "folded": [face for face in mesh.faces if any(not loop.is_convex for loop in face.loops)],
        }
        for kind, elements in defects.items():
            if elements:
                print(kind, len(elements), [[tuple(v.co) for v in e.verts] for e in elements[:2]])
        assert not any(defects.values())
        return len(mesh.faces), mesh.calc_volume(signed=True)
    finally:
        mesh.free()


def check_head_taper(addon, obj, modifier, model):
    """Measure M6 flats in the first runout with zero chamfer."""
    addon.operators.apply_preset_to_modifier(obj, modifier, "M6_COARSE", unit_scale=0.01)
    major, minor = 0.6, 0.4917
    floor, crest = (minor, major) if model == "Bolt" else (major, minor)
    widths = []
    for weight in (0, 0.25, 0.5, 0.75, 1):
        for taper in (0, 1):
            addon.operators.set_modifier_inputs(modifier, dict(
                shank_length=0.1, shank_dia=floor + weight * (crest - floor),
                div_count=48, width_runout=taper, clearance=0.0, crest_chamfer=0.0,
            ))
            obj.update_tag()
            bpy.context.view_layer.update()
            check_mesh(obj)
            evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
            # At 3/8 turn, bracket each flat center by its nearest two rows.
            # Narrowing a tooth also moves the neighboring flank endpoints.
            points = [v.co for v in evaluated.data.vertices if v.co.x > 0 and abs(v.co.x + v.co.y) < 1e-6]

            def flat_width(center):
                return min(p.z for p in points if p.z > center) - max(p.z for p in points if p.z < center)

            outer = flat_width(-0.16275)
            inner = flat_width(-0.21275)
            widths.append((outer, inner) if model == "Bolt" else (inner, outer))
    tooth, groove = widths[0]
    for index, (tooth_width, groove_width) in enumerate(widths[1::2]):
        weight = index / 4
        assert abs(tooth_width - (widths[1][0] * (1 - weight) + tooth * weight)) < 1e-6
        assert abs(groove_width - (widths[1][1] * (1 - weight) + widths[-1][1] * weight)) < 1e-6
    assert widths[1][0] < tooth and widths[-1][1] < groove


def check_width_runout(addon, obj, modifier, model):
    """Sample M6 at the vanish point and along the tooth or groove."""
    for diameter in (0.4917, 0.6):
        outer = diameter < 0.6
        samples = []
        for strength in (0, 0.25, 0.5, 0.75, 0.8, 0.9, 1):
            addon.operators.set_modifier_inputs(modifier, dict(shank_dia=diameter, width_runout=strength))
            obj.update_tag()
            bpy.context.view_layer.update()
            evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
            widths = []
            for phase in (0.3125, 0.375, 0.5, 0.625):
                angle = math.tau * phase
                center = -0.119 - 0.1 * (phase + (0.0625 if outer else 0.5625))
                heights = [v.co.z for v in evaluated.data.vertices
                           if abs(math.atan2(v.co.x, v.co.y) % math.tau - angle) < 1e-5]
                widths.append(min(z for z in heights if z > center) - max(z for z in heights if z < center))
            assert all(a <= b + 1e-6 for a, b in zip(widths, widths[1:])), (model, diameter, strength, widths)
            samples.append(widths)
        for column in zip(*samples):
            assert all(a + 1e-6 >= b for a, b in zip(column, column[1:])), column
        assert max(samples[0]) - min(samples[0]) < 1e-6
        assert 0.049 < samples[-1][0] / samples[0][0] < 0.051
        assert samples[4][0] < 0.06 * samples[0][0] and samples[4][-1] > samples[-1][-1]


def main():
    root = Path(__file__).resolve().parents[1]
    sys.path.insert(0, str(root.parent))
    addon = importlib.import_module(root.name)
    addon.register()
    try:
        for model in ("Bolt", "Nut"):
            bpy.ops.mesh.bolt_gn_add(model_type=model, head_type="None", bit_type="None")
            obj = bpy.context.object
            modifier = obj.modifiers["Bolt_GN"]
            check_head_taper(addon, obj, modifier, model)
            check_width_runout(addon, obj, modifier, model)
            for category in addon.presets.PRESET_CATEGORIES.values():
                preset = category["default_preset"]
                addon.operators.apply_preset_to_modifier(obj, modifier, preset, unit_scale=0.01)
                for divisions, runout, taper in [(36, addon.presets.DEFAULT_DEPTH_RUNOUT, 0.5),
                                                (32, 1.0, 1.0), (64, 0.0, 0.0), (64, 0.0, 1.0)]:
                    results = []
                    print(model, preset, divisions, runout, taper)
                    for chamfer in (0.0, 0.5, 1.0):
                        addon.operators.set_modifier_inputs(modifier, dict(
                            div_count=divisions, depth_runout=runout, width_runout=taper,
                            crest_chamfer=chamfer,
                        ))
                        obj.update_tag()
                        bpy.context.view_layer.update()
                        results.append(check_mesh(obj))
                    assert len({count for count, volume in results}) == 1, results
                    # Narrow crests can already reach their trim limit at 0.5.
                    assert all(0 < volume < results[0][1] for _, volume in results[1:]), results

            for preset in addon.presets.PRESETS:
                addon.operators.apply_preset_to_modifier(obj, modifier, preset, unit_scale=0.01)
                addon.operators.set_modifier_inputs(modifier, dict(
                    div_count=32, width_runout=0.5, crest_chamfer=0.8, clearance=0.005,
                ))
                obj.update_tag()
                bpy.context.view_layer.update()
                try:
                    check_mesh(obj)
                except AssertionError:
                    print("Failed:", model, preset)
                    raise
            print(model, len(addon.presets.PRESETS), "presets passed with clearance")
    finally:
        addon.unregister()


if __name__ == "__main__":
    main()
