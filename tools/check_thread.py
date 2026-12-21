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
    """Measure M6 flats at the same Z-phase (u_center = 1.625, delta = 0.0625) with zero chamfer."""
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
            center_z = -0.1815  # u_center = 1.625 (0.0625 turn past u_center_start = 1.5625)

            def flat_width(phase_frac):
                angle = math.tau * phase_frac
                heights = [v.co.z for v in evaluated.data.vertices
                           if abs(math.atan2(v.co.x, v.co.y) % math.tau - angle) < 1e-5]
                return min(z for z in heights if z > center_z) - max(z for z in heights if z < center_z)

            outer = flat_width(0.5625)
            inner = flat_width(0.0625)
            widths.append((outer, inner) if model == "Bolt" else (inner, outer))
    tooth, groove = widths[0]
    for index, (tooth_width, groove_width) in enumerate(widths[1::2]):
        weight = index / 4
        assert abs(tooth_width - (widths[1][0] * (1 - weight) + tooth * weight)) < 1e-6
        assert abs(groove_width - (widths[1][1] * (1 - weight) + widths[-1][1] * weight)) < 1e-6
    assert widths[1][0] < tooth and widths[-1][1] < groove


def check_width_runout(addon, obj, modifier, model):
    """Sample M6 at the vanish point and along the tooth or groove at unified Z-phase."""
    for diameter in (0.4917, 0.6):
        outer = diameter < 0.6
        samples = []
        for strength in (0, 0.25, 0.5, 0.75, 0.8, 0.9, 1):
            addon.operators.set_modifier_inputs(modifier, dict(shank_dia=diameter, width_runout=strength))
            obj.update_tag()
            bpy.context.view_layer.update()
            evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
            widths = []
            c_off = 0.0625 if outer else 0.5625
            for delta in (0.0, 0.0625, 0.1875, 0.3125):
                u_center = 1.5625 + delta
                phase = (u_center - c_off) % 1.0
                angle = math.tau * phase
                center = -0.119 - 0.1 * (u_center - 1.0)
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


def check_height_and_end_controls(addon, obj, modifier, model):
    """Verify additive End Thickness total height and non-invasive End Phase Offset."""
    addon.operators.apply_preset_to_modifier(obj, modifier, "M6_COARSE", unit_scale=0.01)
    shank_len, thread_h, extra_h = 0.1, 0.6, 0.15

    def eval_verts():
        obj.update_tag()
        bpy.context.view_layer.update()
        check_mesh(obj)
        return [v.co.copy() for v in obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data.vertices]

    addon.operators.set_modifier_inputs(modifier, dict(
        shank_length=shank_len, thread_height=thread_h, extra_height=extra_h,
        clearance=0.0, end_thickness=0.065, end_phase_offset=0.0, div_count=36,
    ))
    base_verts = eval_verts()
    expected_base = -(shank_len + thread_h + extra_h + 0.065)
    assert abs(min(v.z for v in base_verts) - expected_base) < 1e-6, (model, min(v.z for v in base_verts), expected_base)
    # Mid-thread reference vertices (between top and bottom runouts)
    mid_ref = sorted((round(v.x, 5), round(v.y, 5), round(v.z, 5)) for v in base_verts if -0.45 < v.z < -0.25)
    assert mid_ref

    for end_t in (0.0001, 0.01, 0.065, 0.15):
        expected_min_z = -(shank_len + thread_h + extra_h + end_t)
        for phase_off in (0.0, 0.25, 0.5):
            addon.operators.set_modifier_inputs(modifier, dict(
                end_thickness=end_t, end_phase_offset=phase_off,
            ))
            verts = eval_verts()
            assert abs(min(v.z for v in verts) - expected_min_z) < 1e-6, (model, end_t, phase_off, min(v.z for v in verts), expected_min_z)
            mid_cur = sorted((round(v.x, 5), round(v.y, 5), round(v.z, 5)) for v in verts if -0.45 < v.z < -0.25)
            assert mid_cur == mid_ref, (model, end_t, phase_off, "mid-thread shifted")

    if model == "Nut":
        id_map = addon.nodes.main_tree.get_socket_id_map(modifier.node_group)
        cap_t = getattr(modifier.properties.inputs, id_map["cap_thickness"]).value
        expected_min_z = -(shank_len + thread_h + extra_h + 0.065)
        for nut_type in ("Hex", "Lock", "12-Point", "Cylinder", "Cap"):
            addon.operators.set_modifier_inputs(modifier, dict(
                nut_type=nut_type, end_thickness=0.065, end_phase_offset=0.0,
            ))
            verts = eval_verts()
            min_z = min(v.z for v in verts)
            if nut_type in ("Hex", "12-Point", "Cylinder"):
                assert abs(min_z - expected_min_z) < 1e-6, (nut_type, min_z, expected_min_z)
            elif nut_type == "Cap":
                assert abs((min_z + cap_t) - expected_min_z) < 1e-6, (nut_type, min_z + cap_t, expected_min_z)
        addon.operators.set_modifier_inputs(modifier, dict(nut_type="Hex"))


def check_mating_alignment(addon):
    """Verify same-spec Bolt and Cap Nut align in length, bottom fade-out, and clear without overlap."""
    bpy.ops.mesh.bolt_gn_add(model_type="Bolt", head_type="None", bit_type="None")
    bolt = bpy.context.object
    bolt_mod = bolt.modifiers["Bolt_GN"]
    bpy.ops.mesh.bolt_gn_add(model_type="Nut", nut_type="Cap")
    nut = bpy.context.object
    nut_mod = nut.modifiers["Bolt_GN"]
    try:
        id_map = addon.nodes.main_tree.get_socket_id_map(nut_mod.node_group)
        for preset, equal_h in (("M6_COARSE", 0.6), ("BTL_24_410", None)):
            addon.operators.apply_preset_to_modifier(bolt, bolt_mod, preset, unit_scale=0.01, model_type="Bolt")
            addon.operators.apply_preset_to_modifier(nut, nut_mod, preset, unit_scale=0.01, model_type="Nut")
            if equal_h is not None:
                addon.operators.set_modifier_inputs(bolt_mod, dict(thread_height=equal_h))
                addon.operators.set_modifier_inputs(nut_mod, dict(thread_height=equal_h))
            addon.operators.set_modifier_inputs(bolt_mod, dict(clearance=0.0, end_phase_offset=0.0))
            addon.operators.set_modifier_inputs(nut_mod, dict(clearance=0.0, end_phase_offset=0.0))
            bolt.update_tag()
            nut.update_tag()
            bpy.context.view_layer.update()
            b_eval = bolt.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
            n_eval = nut.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
            b_min_z = min(v.co.z for v in b_eval.vertices)
            cap_t = getattr(nut_mod.properties.inputs, id_map["cap_thickness"]).value
            n_floor_z = min(v.co.z for v in n_eval.vertices) + cap_t
            assert abs(b_min_z - n_floor_z) < 1e-6, (preset, b_min_z, n_floor_z)

            pitch = getattr(nut_mod.properties.inputs, id_map["pitch"]).value
            r_maj = getattr(nut_mod.properties.inputs, id_map["major_dia"]).value * 0.5
            r_min = getattr(nut_mod.properties.inputs, id_map["minor_dia"]).value * 0.5
            depth = r_maj - r_min

            def bottom_protrusion_z(mesh, is_bolt, clr):
                # Measure lowest vertex protruding >10% of thread depth from local floor
                r_floor = (r_min - clr) if is_bolt else (r_maj + clr)
                thresh = depth * 0.10
                zs = []
                for v in mesh.vertices:
                    if v.co.z > -pitch:
                        continue
                    r = math.hypot(v.co.x, v.co.y)
                    if (is_bolt and r > r_floor + thresh) or (not is_bolt and r < r_floor - thresh and v.co.z > n_floor_z + 1e-4):
                        zs.append(v.co.z)
                return min(zs)

            # Bottom fade-out Z must align within <0.03*pitch at both clearance=0 and clearance>0
            for clr in (0.0, 0.005):
                addon.operators.set_modifier_inputs(bolt_mod, dict(clearance=clr, end_phase_offset=0.0))
                addon.operators.set_modifier_inputs(nut_mod, dict(clearance=clr, end_phase_offset=0.0))
                bolt.update_tag()
                nut.update_tag()
                bpy.context.view_layer.update()
                bm = bolt.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
                nm = nut.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
                bz = bottom_protrusion_z(bm, True, clr)
                nz = bottom_protrusion_z(nm, False, clr)
                assert abs(bz - nz) < 0.035 * pitch, (preset, clr, bz, nz, abs(bz - nz) / pitch)

            # With positive clearance, Bolt and Cap Nut must never intersect (even with +0.5 Nut end offset)
            for nut_off in (0.0, 0.5):
                addon.operators.set_modifier_inputs(bolt_mod, dict(clearance=0.005, end_phase_offset=0.0))
                addon.operators.set_modifier_inputs(nut_mod, dict(clearance=0.005, end_phase_offset=nut_off))
                bolt.update_tag()
                nut.update_tag()
                bpy.context.view_layer.update()
                check_mesh(bolt)
                check_mesh(nut)
                bm_b, bm_n = bmesh.new(), bmesh.new()
                try:
                    bm_b.from_mesh(bolt.evaluated_get(bpy.context.evaluated_depsgraph_get()).data)
                    bm_n.from_mesh(nut.evaluated_get(bpy.context.evaluated_depsgraph_get()).data)
                    overlaps = BVHTree.FromBMesh(bm_b).overlap(BVHTree.FromBMesh(bm_n))
                    assert not overlaps, (preset, nut_off, len(overlaps))
                finally:
                    bm_b.free()
                    bm_n.free()
    finally:
        bpy.data.objects.remove(bolt, do_unlink=True)
        bpy.data.objects.remove(nut, do_unlink=True)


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
            check_height_and_end_controls(addon, obj, modifier, model)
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
        check_mating_alignment(addon)
        print("Bolt-Nut mating alignment & clearance checks passed")
    finally:
        addon.unregister()


if __name__ == "__main__":
    main()
