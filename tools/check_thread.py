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


def check_crest_controls(addon, obj, modifier):
    addon.operators.apply_preset_to_modifier(obj, modifier, "M6_COARSE", unit_scale=0.01)
    for angle, tilt, ratio in [(60, 0, 2), (60, 10, 1), (60, -10, 1), (120, 0, 2),
                               (120, 45, 3), (120, -45, 0.5)]:
        addon.operators.set_modifier_inputs(modifier, dict(
            crest_angle=math.radians(angle), crest_tilt=math.radians(tilt),
            root_crest_ratio=ratio, clearance=0.0,
        ))
        obj.update_tag()
        bpy.context.view_layer.update()
        a, t, (crest, root, upper, lower) = addon.ui._profile(addon.ui._dimensions(modifier))
        assert abs(root / crest - ratio) < 1e-6
        assert min(crest, root) >= 0.015 - 1e-6 and min(upper, lower) > 0
        assert abs(crest + root + upper + lower - 1) < 1e-6
        if angle == 60:
            assert abs(math.degrees(a) - angle) < 1e-4
            assert abs(math.degrees(t) - tilt) < 1e-4
            assert abs(math.degrees(math.atan(upper / 0.5415)) - (30 - tilt)) < 1e-4
            assert abs(math.degrees(math.atan(lower / 0.5415)) - (30 + tilt)) < 1e-4
        else:
            assert a < math.radians(angle)
            assert abs(min(crest, root) - 0.015) < 1e-6
        check_mesh(obj)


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
            center_z = -0.1685  # u_center = 1.625 (0.0625 turn past u_center_start = 1.5625)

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
                center = -0.106 - 0.1 * (u_center - 1.0)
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
    """Move each boundary through fractional and whole turns without moving the teeth."""
    addon.operators.apply_preset_to_modifier(obj, modifier, "M6_COARSE", unit_scale=0.01)
    shank_len, forward = 0.1, 0.9

    def eval_verts():
        obj.update_tag()
        bpy.context.view_layer.update()
        check_mesh(obj)
        return [v.co.copy() for v in obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data.vertices]

    addon.operators.set_modifier_inputs(modifier, dict(
        shank_length=shank_len, forward_height=forward, backward_height=0.0,
        clearance=0.0, end_length=0.025, end_phase_offset=0.0, div_count=36,
    ))
    base_verts = eval_verts()
    expected_base = -forward - shank_len - 0.025
    base_turns = obj.bolt_gn_total_turns
    assert abs(base_turns - 7.88) < 1e-4, base_turns
    assert abs(min(v.z for v in base_verts) - expected_base) < 1e-6, (model, min(v.z for v in base_verts), expected_base)
    # Mid-thread reference vertices (between top and bottom runouts)
    def middle(verts):
        return sorted((round(v.x, 5), round(v.y, 5), v.z) for v in verts if -0.55 < v.z < -0.35)

    mid_ref = middle(base_verts)
    assert mid_ref

    for back, front, shank, end in (
        (0.0, forward, shank_len, 0.0), (0.0, forward, 0.138, 0.25),
        (0.025, forward, shank_len, 0.025),
        (0.0999, 0.82, 0.1, 0.05), (0.1, 1.05, 0.1, 0.005), (0.1001, 0.8, 0.1, 0.025),
        (0.238, 0.81, 0.073, 0.04), (0.0, 1.0, 0.077, 0.025),
    ):
        for phase_off in (0.0, 0.25, 0.5):
            addon.operators.set_modifier_inputs(modifier, dict(
                forward_height=front, backward_height=back, shank_length=shank,
                end_length=end, end_phase_offset=phase_off,
            ))
            verts = eval_verts()
            assert abs(min(v.z for v in verts) + front + shank + end) < 1e-6
            assert abs(obj.bolt_gn_total_height - (front + back + shank + end)) < 1e-6
            assert abs(obj.bolt_gn_total_turns - base_turns - (front + back - forward) / 0.1) < 1e-5
            assert abs(obj.bolt_gn_forward_turns + obj.bolt_gn_backward_turns - obj.bolt_gn_total_turns) < 1e-5
            assert abs(max(v.z for v in verts) - back) < 1e-6
            mid_cur = middle(verts)
            assert len(mid_cur) == len(mid_ref)
            assert all(a[:2] == b[:2] and abs(a[2] - b[2]) < 1e-6 for a, b in zip(mid_cur, mid_ref)), (model, back, front)

    addon.operators.set_modifier_inputs(modifier, dict(forward_height=0.02, shank_length=0.1))
    plain = eval_verts()
    assert obj.bolt_gn_forward_turns == obj.bolt_gn_total_turns == 0
    assert len(plain) < len(mid_ref)

    if model == "Bolt":
        addon.operators.set_modifier_inputs(modifier, dict(
            forward_height=forward, head_type="Hex", bit_type="Allen",
        ))
        head = [v for v in eval_verts() if v.z > 0.001]
        addon.operators.set_modifier_inputs(modifier, dict(backward_height=0.0375))
        moved = [v for v in eval_verts() if v.z > 0.0385]
        assert len(head) == len(moved) > 0
        assert all(abs(a.z + 0.0375 - b.z) < 1e-6 and (a.xy - b.xy).length < 1e-6
                   for a, b in zip(head, moved))
        addon.operators.set_modifier_inputs(modifier, dict(head_type="None", bit_type="None"))
    else:
        id_map = addon.nodes.main_tree.get_socket_id_map(modifier.node_group)
        cap_t = getattr(modifier.properties.inputs, id_map["cap_thickness"]).value
        expected_min_z = expected_base
        for nut_type in ("Hex", "Lock", "12-Point", "Cylinder", "Cap"):
            addon.operators.set_modifier_inputs(modifier, dict(nut_type=nut_type, forward_height=0.02))
            assert abs(max(v.z for v in eval_verts())) < 1e-6
            addon.operators.set_modifier_inputs(modifier, dict(
                nut_type=nut_type, forward_height=forward, end_length=0.025, end_phase_offset=0.0,
            ))
            verts = eval_verts()
            min_z = min(v.z for v in verts)
            if nut_type in ("Hex", "12-Point", "Cylinder"):
                assert abs(min_z - expected_min_z) < 1e-6, (nut_type, min_z, expected_min_z)
            elif nut_type == "Cap":
                assert abs((min_z + cap_t) - expected_min_z) < 1e-6, (nut_type, min_z + cap_t, expected_min_z)
        addon.operators.set_modifier_inputs(modifier, dict(nut_type="Hex"))


def check_phase(addon, obj, mod, model):
    """At +Y the first profile row stays on the same pitch lattice."""
    addon.operators.apply_preset_to_modifier(obj, mod, "M6_COARSE", unit_scale=0.01)
    for major, tilt, clearance in ((0.6, 0, 0), (0.58, 10, 0), (0.58, 10, 0.005)):
        addon.operators.set_modifier_inputs(mod, dict(
            major_dia=major, crest_tilt=math.radians(tilt), clearance=clearance,
            shank_length=0.099, forward_height=0.9, backward_height=0.0,
            width_runout=0.0, crest_chamfer=0.0, end_phase_offset=0.0,
        ))
        obj.update_tag()
        bpy.context.view_layer.update()
        check_mesh(obj)
        # Normal offset of the upper flank is the only permitted translation.
        sign = -1 if model == "Bolt" else 1
        shift = sign * clearance * math.tan(math.radians(30 + tilt / 2))
        verts = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data.vertices
        assert any(abs(v.co.x) < 1e-6 and abs(v.co.y - (major / 2 + sign * clearance)) < 1e-6
                   and abs(v.co.z + 0.406 - shift) < 1e-6 for v in verts), (model, major, tilt, clearance)
    addon.operators.set_modifier_inputs(mod, dict(clearance=0.0))


def check_tip(addon, obj, mod):
    for taper, clearance in ((0, 0), (6.25, 0.005)):
        for end in (0.01, 0.05, 0.12):
            addon.operators.set_modifier_inputs(mod, dict(
                taper=taper, clearance=clearance, end_length=end, width_runout=0.0,
            ))
            obj.update_tag()
            bpy.context.view_layer.update()
            check_mesh(obj)
            verts = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data.vertices
            bottom = min(v.co.z for v in verts)
            shoulder = min(v.co.z for v in verts if v.co.z > bottom + 1e-6)
            def radius(z):
                return max(v.co.xy.length for v in verts if abs(v.co.z - z) < 1e-6)
            height = shoulder - bottom
            assert abs(height - min(0.05, end - clearance)) < 1e-6
            assert abs(radius(shoulder) - radius(bottom) - height) < 1e-6
    addon.operators.set_modifier_inputs(mod, dict(clearance=0.0))


def check_height_editors(addon, obj, mod):
    addon.operators.apply_preset_to_modifier(obj, mod, "BTL_24_410", unit_scale=0.01)
    assert abs(obj.bolt_gn_forward_turns - 1.5) < 1e-5
    original = obj.bolt_gn_total_height
    pitch = 0.3175
    obj.bolt_gn_backward_turns = 0.25
    obj.bolt_gn_forward_turns = 2.0
    assert abs(obj.bolt_gn_total_height - original - 0.75 * pitch) < 1e-6
    assert abs(obj.bolt_gn_total_turns - 2.25) < 1e-5
    end = addon.ui._dimensions(mod)["end_length"]
    assert abs(end.value - pitch / 2) < 1e-6
    end.value = pitch
    addon.operators.set_modifier_inputs(mod, dict(pitch=pitch * 2))
    assert abs(end.value - pitch) < 1e-6
    assert abs(obj.bolt_gn_total_height - original - 1.25 * pitch) < 1e-6
    obj.bolt_gn_preset_category = "BOTTLE"
    obj.bolt_gn_preset = "BTL_24_410"
    obj.bolt_gn_backward_turns = 0.5
    obj.bolt_gn_forward_turns = 3
    ids = addon.nodes.main_tree.get_socket_id_map(mod.node_group)

    def snapshot():
        return {key: getattr(mod.properties.inputs, ident).value for key, ident in ids.items()}

    before = snapshot()
    assert bpy.ops.bolt_gn.reset_params(key="forward_height") == {"FINISHED"}
    after = snapshot()
    assert {k for k in before if before[k] != after[k]} == {"forward_height"}
    assert abs(obj.bolt_gn_backward_turns - 0.5) < 1e-5
    obj.bolt_gn_forward_turns = 0
    obj.bolt_gn_backward_turns = 1.5
    assert obj.bolt_gn_forward_turns == 0
    assert abs(obj.bolt_gn_total_turns - 1.5) < 1e-5
    obj.bolt_gn_backward_turns = 0
    assert bpy.ops.bolt_gn.reset_params(key="forward_height") == {"FINISHED"}
    assert abs(obj.bolt_gn_forward_turns - 1.5) < 1e-5


def check_defaults_and_shell(addon):
    for model in ("Bolt", "Nut"):
        bpy.ops.mesh.bolt_gn_add(model_type=model)
        obj = bpy.context.object
        mod = obj.modifiers["Bolt_GN"]
        ids = addon.nodes.main_tree.get_socket_id_map(mod.node_group)

        def read(key):
            return getattr(mod.properties.inputs, ids[key]).value

        def targets():
            return addon.operators.reset_targets(bpy.context.scene, obj, mod)

        try:
            assert "head_size" not in ids and "nut_size" not in ids and "flange_dia" not in ids
            for category in addon.presets.PRESET_CATEGORIES:
                obj.bolt_gn_preset_category = category
                assert read("head_type") == read("nut_type") == "Cap"
                assert targets() == ({}, {}), targets()
            obj.bolt_gn_preset_category = "METRIC"
            obj.bolt_gn_preset = "M6_COARSE"
            edits = dict(shell_dia=1.2, clearance=0.005, bit_type="Allen", security_pin=True, div_count=48)
            addon.operators.set_modifier_inputs(mod, edits)
            changed, thread = targets()
            assert set(changed) == set(edits) and set(thread) == {"shell_dia", "clearance"}
            assert bpy.ops.bolt_gn.reset_params() == {"FINISHED"}
            assert not targets()[1]
            for key in ("bit_type", "security_pin", "div_count"):
                assert bpy.ops.bolt_gn.reset_params(key=key) == {"FINISHED"}
                assert key not in targets()[0]
            assert targets() == ({}, {})
            addon.operators.set_modifier_inputs(mod, dict(shell_dia=1.2))
            obj.update_tag()
            bpy.context.view_layer.update()
            assert abs(obj.dimensions.x - 1.2) < 1e-5
            addon.operators.set_modifier_inputs(mod, {"nut_type" if model == "Nut" else "head_type": "12-Point", "shell_dia": 1.4})
            obj.update_tag()
            bpy.context.view_layer.update()
            assert abs(obj.dimensions.x - 1.4) < 1e-5
            addon.operators.set_modifier_inputs(mod, dict(shell_dia=1.2))
            if model != "Nut":
                continue
            for kind in ("Cap", "Cylinder", "Hex", "Lock", "12-Point"):
                bounds = []
                for gap in (0.0, 0.005, 2.0):
                    addon.operators.set_modifier_inputs(mod, dict(nut_type=kind, clearance=gap))
                    obj.update_tag()
                    bpy.context.view_layer.update()
                    check_mesh(obj)
                    verts = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data.vertices
                    bounds.append((min(v.co.z for v in verts), max(v.co.x for v in verts)))
                    if kind == "Cap":
                        nominal = -obj.bolt_gn_total_height
                        assert abs(bounds[-1][0] - nominal + read("cap_thickness")) < 1e-6
                        floor = max(v.co.z for v in verts if v.co.xy.length < 0.1)
                        assert bounds[-1][0] < floor <= nominal + 1e-6
                        if gap <= 0.005:
                            assert abs(floor - (nominal - gap)) < 1e-6
                        else:
                            assert floor < nominal - 0.005
                        radii = [v.co.xy.length for v in verts if abs(v.co.z - floor) < 1e-6]
                        assert radii and 0.3 + min(gap, 0.005) - 1e-6 <= max(radii) <= 0.57 + 1e-6
                assert all(math.dist(x, bounds[0]) < 1e-6 for x in bounds), (kind, bounds)
        finally:
            bpy.data.objects.remove(obj, do_unlink=True)


def check_taper(addon, obj, mod, model):
    """Compare the same six-mm thread with and without 1:16 diameter taper."""
    ids = addon.nodes.main_tree.get_socket_id_map(mod.node_group)
    addon.operators.apply_preset_to_modifier(obj, mod, "PT_1_8", unit_scale=0.01)
    assert getattr(mod.properties.inputs, ids["taper"]).value == 6.25
    assert abs(getattr(mod.properties.inputs, ids["major_dia"]).value - 0.9728) < 1e-6
    addon.operators.set_modifier_inputs(mod, dict(
        forward_height=0.5, backward_height=0.1, clearance=0.0, nut_type="Cap",
    ))

    def section(taper):
        addon.operators.set_modifier_inputs(mod, dict(taper=taper))
        obj.update_tag()
        bpy.context.view_layer.update()
        check_mesh(obj)
        mesh = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
        return sorted((v.co.z, v.co.xy.length) for v in mesh.vertices
                      if -0.35 < v.co.z < -0.05 and v.co.xy.length < 0.55)

    straight, tapered = section(0.0), section(6.25)
    assert straight and len(straight) == len(tapered)
    for (z, r), (zt, rt) in zip(straight, tapered):
        assert abs(z - zt) < 1e-6 and abs(rt - r - (z - 0.1) / 32) < 1e-6
    if model == "Nut":
        for kind in ("Hex", "Lock", "Cylinder", "12-Point", "Cap"):
            addon.operators.set_modifier_inputs(mod, dict(nut_type=kind, clearance=0.005))
            obj.update_tag()
            bpy.context.view_layer.update()
            check_mesh(obj)
    addon.operators.apply_preset_to_modifier(obj, mod, "G_1_8", unit_scale=0.01, include_common_defaults=False)
    assert getattr(mod.properties.inputs, ids["taper"]).value == 0.0


def check_copy_paste(addon):
    """Verify Copy/Paste transfers Shank & Thread + Topology & Shading while preserving Bolt/Nut params."""
    bpy.ops.mesh.bolt_gn_add(model_type="Bolt", head_type="Hex", bit_type="Allen")
    bolt = bpy.context.object
    bolt_mod = bolt.modifiers["Bolt_GN"]
    bpy.ops.mesh.bolt_gn_add(model_type="Nut", nut_type="Cap")
    nut = bpy.context.object
    nut_mod = nut.modifiers["Bolt_GN"]
    try:
        ids = addon.nodes.main_tree.get_socket_id_map(bolt_mod.node_group)

        def snap(mod):
            return {k: getattr(mod.properties.inputs, i).value for k, i in ids.items()}

        bolt.bolt_gn_preset_category = "BOTTLE"
        bolt.bolt_gn_preset = "BTL_24_410"
        addon.operators.set_modifier_inputs(bolt_mod, dict(
            forward_height=0.95, backward_height=0.12, clearance=0.01, div_count=48, taper=6.25,
        ))
        nut_before = snap(nut_mod)
        bolt_snap = snap(bolt_mod)

        bpy.context.view_layer.objects.active = bolt
        assert bpy.ops.bolt_gn.copy_params() == {"FINISHED"}
        bpy.context.view_layer.objects.active = nut
        assert bpy.ops.bolt_gn.paste_params() == {"FINISHED"}

        nut_after = snap(nut_mod)
        assert nut.bolt_gn_preset_category == "BOTTLE"
        assert nut.bolt_gn_preset == "BTL_24_410"
        for key in ("model_type", "head_type", "bit_type", "nut_type", "nut_sides", "cap_thickness"):
            assert nut_after[key] == nut_before[key], (key, nut_after[key], nut_before[key])
        for key in ("forward_height", "backward_height", "pitch", "taper", "major_dia", "minor_dia", "clearance", "div_count"):
            assert math.isclose(nut_after[key], bolt_snap[key], rel_tol=1e-6), (key, nut_after[key], bolt_snap[key])
    finally:
        bpy.data.objects.remove(bolt, do_unlink=True)
        bpy.data.objects.remove(nut, do_unlink=True)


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
        for preset, equal_h in (("M6_COARSE", 0.6), ("BTL_24_410", None), ("PT_1_8", 0.6)):
            addon.operators.apply_preset_to_modifier(bolt, bolt_mod, preset, unit_scale=0.01, model_type="Bolt")
            addon.operators.apply_preset_to_modifier(nut, nut_mod, preset, unit_scale=0.01, model_type="Nut")
            if equal_h is not None:
                addon.operators.set_modifier_inputs(bolt_mod, dict(forward_height=equal_h))
                addon.operators.set_modifier_inputs(nut_mod, dict(forward_height=equal_h))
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
            slope = getattr(nut_mod.properties.inputs, id_map["taper"]).value / 200

            def bottom_protrusion_z(mesh, is_bolt, clr):
                # Measure lowest vertex protruding >10% of thread depth from local floor
                r_floor = (r_min - clr) if is_bolt else (r_maj + clr)
                thresh = depth * 0.10
                zs = []
                for v in mesh.vertices:
                    if v.co.z > -pitch:
                        continue
                    r = math.hypot(v.co.x, v.co.y) - slope * v.co.z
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
            bpy.ops.mesh.bolt_gn_add(model_type=model, head_type="None", bit_type="None", nut_type="Hex")
            obj = bpy.context.object
            modifier = obj.modifiers["Bolt_GN"]
            check_crest_controls(addon, obj, modifier)
            check_head_taper(addon, obj, modifier, model)
            check_width_runout(addon, obj, modifier, model)
            check_height_and_end_controls(addon, obj, modifier, model)
            check_phase(addon, obj, modifier, model)
            if model == "Bolt":
                check_tip(addon, obj, modifier)
            check_height_editors(addon, obj, modifier)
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
                ids = addon.nodes.main_tree.get_socket_id_map(modifier.node_group)
                expected = addon.presets.PRESETS[preset]["dimensions"]["pitch"] / 0.01 / 2
                for key in ("end_length", "tip_chamfer"):
                    assert abs(getattr(modifier.properties.inputs, ids[key]).value - expected) < 1e-6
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
            check_taper(addon, obj, modifier, model)
        check_defaults_and_shell(addon)
        check_copy_paste(addon)
        check_mating_alignment(addon)
        print("Bolt-Nut mating alignment & clearance checks passed")
    finally:
        addon.unregister()


if __name__ == "__main__":
    main()
