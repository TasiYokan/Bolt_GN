# SPDX-License-Identifier: GPL-3.0-or-later
"""Hierarchical thread presets: ISO Metric, Imperial (UNC/UNF/G/PT), and Bottle Necks (GPI/SPI & ISBT).

All physical dimensions are stored in meters and divided by the active unit_scale
when applied to a Geometry Nodes modifier. Dimensionless thread profile parameters
are stored separately under `profile` so they are never scaled by unit_scale.
"""

import math
import operator

MM = 0.001
INCH = 0.0254

# Fixed transition margin (in pitches) reserved for top/bottom pure-quad bridges.
# Shared with nodes/thread.py so bottle presets invert exact standard turn counts.
THREAD_TRANS_MARGIN = 0.35
MIN_RUNOUT_TURNS = 0.1


def depth_runout_from_turns(turns: float) -> float:
    """Map a fade length in revolutions to the normalized sharpness control."""
    return (1.0 - turns) / (1.0 - MIN_RUNOUT_TURNS)


DEFAULT_DEPTH_RUNOUT = 0.5
DEFAULT_WIDTH_RUNOUT = 0.8
DEFAULT_END_RATIO = 0.25
MIN_END_RATIO = 0.05
MAX_END_RATIO = 0.50


_SCALAR_MATH = {
    "ADD": operator.add, "SUBTRACT": operator.sub, "MULTIPLY": operator.mul,
    "DIVIDE": operator.truediv, "MAXIMUM": max, "MINIMUM": min,
    "ARCTANGENT": math.atan, "ARCSINE": math.asin, "SINE": math.sin,
    "COSINE": math.cos, "TANGENT": math.tan,
}


def thread_profile(major, minor, pitch, angle, tilt, ratio, op=lambda name, *args: _SCALAR_MATH[name](*args)):
    """Resolve radians and pitch fractions identically for UI, presets and GN."""
    height = op("MAXIMUM", op("MULTIPLY", op("SUBTRACT", major, minor), 0.5), 1e-7)
    depth = op("DIVIDE", height, pitch)
    # Leave at least 1.5% of pitch on the narrower flat, including at the angle limit.
    flat_min = op("MULTIPLY", 0.015, op("ADD", 1.0, op("MAXIMUM", ratio, op("DIVIDE", 1.0, ratio))))
    budget = op("DIVIDE", op("SUBTRACT", 1.0, flat_min), depth)
    # At A = 2|T| one flank is radial. Stay just inside that boundary for runout.
    limit = op("MULTIPLY", 0.49, op("MINIMUM", angle, op("ARCTANGENT", budget)))
    tilt = op("MAXIMUM", op("MULTIPLY", -1.0, limit), op("MINIMUM", tilt, limit))
    # tan(A/2-T) + tan(A/2+T) = 2 sin(A) / (cos(A) + cos(2T)).
    phi = op("ARCTANGENT", op("MULTIPLY", 0.5, budget))
    offset = op("ARCSINE", op("MULTIPLY", op("SINE", phi), op("COSINE", op("MULTIPLY", 2.0, tilt))))
    angle = op("MINIMUM", angle, op("ADD", phi, offset))
    half = op("MULTIPLY", 0.5, angle)
    upper = op("MULTIPLY", depth, op("TANGENT", op("SUBTRACT", half, tilt)))
    lower = op("MULTIPLY", depth, op("TANGENT", op("ADD", half, tilt)))
    flat = op("SUBTRACT", 1.0, op("ADD", upper, lower))
    crest = op("DIVIDE", flat, op("ADD", 1.0, ratio))
    return angle, tilt, (crest, op("MULTIPLY", crest, ratio), upper, lower)


def reserved_turns(profile, end_ratio):
    """Nominal pitch budget outside the active tooth, excluding the straight shank."""
    crest, root, upper, lower = profile
    top = max(crest + lower + root * 0.5, upper + crest * 0.5)
    bottom = max(lower + crest * 0.5, upper + root * 0.5)
    return top + bottom + THREAD_TRANS_MARGIN + end_ratio

ISO_60_PROFILE: dict[str, object] = {
    "taper": 0.0,
    "crest_angle": math.radians(60),
    "crest_tilt": 0.0,
    "root_crest_ratio": 2.0,
    "depth_runout": DEFAULT_DEPTH_RUNOUT,
    "width_runout": DEFAULT_WIDTH_RUNOUT,
}


def _make_metric_entry(preset_id: str, label: str, dimensions: dict[str, float]) -> dict:
    dims = dict(dimensions)
    bolt_h = dims["shank_length"] + dims.pop("thread_length")
    nut_h = dims.pop("nut_height")
    dims["cap_thickness"] = max((dims["nut_size"] - dims["major_dia"]) * 0.5, nut_h * 0.25)
    return {
        "id": preset_id,
        "label": label,
        "dimensions": dims,
        "bolt_forward_height": bolt_h,
        "nut_forward_height": nut_h,
        "profile": ISO_60_PROFILE,
    }


def _make_uts_entry(
    preset_id: str,
    label: str,
    *,
    major_in: float,
    tpi: float,
    head_size_in: float,
    head_height_in: float,
    bit_size_in: float,
    bit_depth_in: float,
    nut_size_in: float,
    nut_height_in: float,
    shank_len_in: float = 0.0,
    thread_len_in: float | None = None,
) -> dict:
    """Build an ASME B1.1 / B18.2.1 / B18.2.2 / B18.3 / B18.6.3 imperial fastener preset."""
    d = major_in * INCH
    p = INCH / tpi
    nut_s = nut_size_in * INCH
    nut_h = nut_height_in * INCH
    bolt_h = (thread_len_in * INCH) if thread_len_in is not None else d * 2.0
    return {
        "id": preset_id,
        "label": label,
        "dimensions": {
            "head_size": head_size_in * INCH,
            "head_height": head_height_in * INCH,
            "flange_dia": head_size_in * 1.12 * INCH,
            "bit_size": bit_size_in * INCH,
            "bit_depth": bit_depth_in * INCH,
            "shank_length": shank_len_in * INCH,
            "major_dia": d,
            "minor_dia": d - 1.08253175 * p,
            "pitch": p,
            "nut_size": nut_s,
            "cap_thickness": max((nut_s - d) * 0.5, nut_h * 0.25),
        },
        "bolt_forward_height": bolt_h + shank_len_in * INCH,
        "nut_forward_height": nut_h,
        "profile": ISO_60_PROFILE,
    }


def _numbered_uts(series: str, number: int, tpi: int) -> dict:
    """Numbered screws share body dimensions across coarse and fine pitches."""
    major, head, height, bit, depth, nut, thickness = {
        5: (0.125, 7 / 32, 0.084, 3 / 32, 0.057, 5 / 16, 0.109),
        6: (0.138, 1 / 4, 0.093, 7 / 64, 0.064, 5 / 16, 0.114),
        8: (0.164, 1 / 4, 0.110, 9 / 64, 0.077, 11 / 32, 0.130),
        10: (0.190, 5 / 16, 0.120, 5 / 32, 0.090, 3 / 8, 0.130),
    }[number]
    label = f"#{number}-{tpi} {series}" + (' (1/8")' if number == 5 else "")
    return _make_uts_entry(
        f"IMP_{number}_{tpi}_{series}", label, major_in=major, tpi=tpi,
        head_size_in=head, head_height_in=height, bit_size_in=bit, bit_depth_in=depth,
        nut_size_in=nut, nut_height_in=thickness,
    )


def _make_pipe_entry(series: str, size: str, tpi: int, major_mm: float, minor_mm: float) -> dict:
    """Use basic diameters at the bearing plane, without a PT gauge-length correction."""
    # Body and drive are modelling defaults, not pipe thread specifications.
    pitch_mm = 25.4 / tpi
    across = round(major_mm + 5 * pitch_mm)
    return {
        "id": series + "_" + size.replace("/", "_"),
        "label": f"{series} {size} ({tpi} TPI)",
        "dimensions": {
            "major_dia": major_mm * MM,
            "minor_dia": minor_mm * MM,
            "pitch": INCH / tpi,
            "shank_length": 0.0,
            "head_size": across * MM,
            "head_height": round(5.5 * pitch_mm) * MM,
            "flange_dia": (across + round(pitch_mm)) * MM,
            "bit_size": round(major_mm / 2) * MM,
            "bit_depth": round(3 * pitch_mm) * MM,
            "nut_size": across * MM,
            "cap_thickness": round(2 * pitch_mm) * MM,
        },
        "bolt_forward_height": round(11 * pitch_mm) * MM,
        "nut_forward_height": round(8 * pitch_mm) * MM,
        "profile": {
            "taper": 6.25 if series == "PT" else 0.0,
            "crest_angle": math.radians(55),
            "crest_tilt": 0.0,
            "root_crest_ratio": 1.0,
            "depth_runout": DEFAULT_DEPTH_RUNOUT,
            "width_runout": DEFAULT_WIDTH_RUNOUT,
        },
    }


def _make_bottle_entry(
    preset_id: str,
    label: str,
    *,
    major_mm: float,
    minor_mm: float,
    pitch_mm: float,
    turns: float,
    shank_len_mm: float,
    angle_deg: float,
    tilt_deg: float,
    root_crest_ratio: float,
    nut_size_mm: float,
    flange_dia_mm: float | None = None,
    depth_runout: float = 0.8,
    width_runout: float = 0.5,
) -> dict:
    """Build a GPI/SPI or ISBT PET bottle neck finish preset with heights derived from standard turns."""
    angle, tilt, profile = thread_profile(
        major_mm, minor_mm, pitch_mm, math.radians(angle_deg), math.radians(tilt_deg), root_crest_ratio,
    )
    overhead = reserved_turns(profile, DEFAULT_END_RATIO)
    forward_mm = shank_len_mm + (turns + overhead) * pitch_mm
    cap_thickness_mm = max((nut_size_mm - major_mm) * 0.5, 1.2)
    return {
        "id": preset_id,
        "label": label,
        "dimensions": {
            "head_size": nut_size_mm * MM,
            "head_height": max(minor_mm * 0.35, 5.0) * MM,
            "flange_dia": (flange_dia_mm if flange_dia_mm is not None else major_mm * 1.15) * MM,
            "bit_size": minor_mm * 0.45 * MM,
            "bit_depth": minor_mm * 0.25 * MM,
            "shank_length": shank_len_mm * MM,
            "major_dia": major_mm * MM,
            "minor_dia": minor_mm * MM,
            "pitch": pitch_mm * MM,
            "nut_size": nut_size_mm * MM,
            "cap_thickness": cap_thickness_mm * MM,
        },
        "bolt_forward_height": forward_mm * MM,
        "nut_forward_height": forward_mm * MM,
        "profile": {
            "taper": 0.0,
            "crest_angle": angle,
            "crest_tilt": tilt,
            "root_crest_ratio": root_crest_ratio,
            "depth_runout": depth_runout,
            "width_runout": width_runout,
        },
    }


# ISO 228-1 / GB/T 7307: designation, TPI, basic major and minor diameters (mm).
# PT uses the same bearing-plane dimensions; 5/8 and 7/8 extend the ISO 7-1 series.
PIPE_SIZES = [
    ("1/16", 28, 7.723, 6.561),
    ("1/8", 28, 9.728, 8.566),
    ("1/4", 19, 13.157, 11.445),
    ("3/8", 19, 16.662, 14.950),
    ("1/2", 14, 20.955, 18.631),
    ("5/8", 14, 22.911, 20.587),
    ("3/4", 14, 26.441, 24.117),
    ("7/8", 14, 30.201, 27.877),
    ("1", 11, 33.249, 30.291),
]

# Hierarchical source of truth: Category -> [(Group Label, [Preset Entry, ...]), ...]
PRESET_CATEGORIES: dict[str, dict] = {
    "METRIC": {
        "label": "Metric (ISO)",
        "description": "ISO 4014 / 4017 / 4762 / 724 metric screw threads",
        "default_preset": "M6_COARSE",
        "groups": [
            (
                "Coarse",
                [
                    _make_metric_entry(
                        "M2_COARSE",
                        "M2 Coarse (P=0.40)",
                        {
                            "head_size": 4.0 * MM,
                            "head_height": 1.4 * MM,
                            "flange_dia": 4.22 * MM,
                            "bit_size": 1.5 * MM,
                            "bit_depth": 1.0 * MM,
                            "shank_length": 0.0 * MM,
                            "thread_length": 4.0 * MM,
                            "major_dia": 2.0 * MM,
                            "minor_dia": 1.567 * MM,
                            "pitch": 0.40 * MM,
                            "nut_size": 4.0 * MM,
                            "nut_height": 1.6 * MM,
                        },
                    ),
                    _make_metric_entry(
                        "M2.5_COARSE",
                        "M2.5 Coarse (P=0.45)",
                        {
                            "head_size": 4.5 * MM,
                            "head_height": 1.7 * MM,
                            "flange_dia": 4.72 * MM,
                            "bit_size": 2.0 * MM,
                            "bit_depth": 1.25 * MM,
                            "shank_length": 0.0 * MM,
                            "thread_length": 5.0 * MM,
                            "major_dia": 2.5 * MM,
                            "minor_dia": 2.013 * MM,
                            "pitch": 0.45 * MM,
                            "nut_size": 5.0 * MM,
                            "nut_height": 2.0 * MM,
                        },
                    ),
                    _make_metric_entry(
                        "M3_COARSE",
                        "M3 Coarse (P=0.50)",
                        {
                            "head_size": 5.5 * MM,
                            "head_height": 2.0 * MM,
                            "flange_dia": 5.72 * MM,
                            "bit_size": 2.5 * MM,
                            "bit_depth": 1.5 * MM,
                            "shank_length": 0.0 * MM,
                            "thread_length": 6.0 * MM,
                            "major_dia": 3.0 * MM,
                            "minor_dia": 2.459 * MM,
                            "pitch": 0.5 * MM,
                            "nut_size": 5.5 * MM,
                            "nut_height": 2.4 * MM,
                        },
                    ),
                    _make_metric_entry(
                        "M4_COARSE",
                        "M4 Coarse (P=0.70)",
                        {
                            "head_size": 7.0 * MM,
                            "head_height": 2.8 * MM,
                            "flange_dia": 7.22 * MM,
                            "bit_size": 3.0 * MM,
                            "bit_depth": 2.0 * MM,
                            "shank_length": 0.0 * MM,
                            "thread_length": 8.0 * MM,
                            "major_dia": 4.0 * MM,
                            "minor_dia": 3.242 * MM,
                            "pitch": 0.7 * MM,
                            "nut_size": 7.0 * MM,
                            "nut_height": 3.2 * MM,
                        },
                    ),
                    _make_metric_entry(
                        "M5_COARSE",
                        "M5 Coarse (P=0.80)",
                        {
                            "head_size": 8.0 * MM,
                            "head_height": 3.5 * MM,
                            "flange_dia": 8.72 * MM,
                            "bit_size": 4.0 * MM,
                            "bit_depth": 2.5 * MM,
                            "shank_length": 0.0 * MM,
                            "thread_length": 10.0 * MM,
                            "major_dia": 5.0 * MM,
                            "minor_dia": 4.134 * MM,
                            "pitch": 0.8 * MM,
                            "nut_size": 8.0 * MM,
                            "nut_height": 4.0 * MM,
                        },
                    ),
                    _make_metric_entry(
                        "M6_COARSE",
                        "M6 Coarse (P=1.00)",
                        {
                            "head_size": 10.0 * MM,
                            "head_height": 4.0 * MM,
                            "flange_dia": 10.22 * MM,
                            "bit_size": 5.0 * MM,
                            "bit_depth": 3.0 * MM,
                            "shank_length": 0.0 * MM,
                            "thread_length": 12.0 * MM,
                            "major_dia": 6.0 * MM,
                            "minor_dia": 4.917 * MM,
                            "pitch": 1.0 * MM,
                            "nut_size": 10.0 * MM,
                            "nut_height": 5.0 * MM,
                        },
                    ),
                    _make_metric_entry(
                        "M8_COARSE",
                        "M8 Coarse (P=1.25)",
                        {
                            "head_size": 13.0 * MM,
                            "head_height": 5.3 * MM,
                            "flange_dia": 13.27 * MM,
                            "bit_size": 6.0 * MM,
                            "bit_depth": 4.0 * MM,
                            "shank_length": 0.0 * MM,
                            "thread_length": 16.0 * MM,
                            "major_dia": 8.0 * MM,
                            "minor_dia": 6.647 * MM,
                            "pitch": 1.25 * MM,
                            "nut_size": 13.0 * MM,
                            "nut_height": 6.5 * MM,
                        },
                    ),
                    _make_metric_entry(
                        "M10_COARSE",
                        "M10 Coarse (P=1.50)",
                        {
                            "head_size": 17.0 * MM,
                            "head_height": 6.4 * MM,
                            "flange_dia": 16.27 * MM,
                            "bit_size": 8.0 * MM,
                            "bit_depth": 5.0 * MM,
                            "shank_length": 0.0 * MM,
                            "thread_length": 20.0 * MM,
                            "major_dia": 10.0 * MM,
                            "minor_dia": 8.376 * MM,
                            "pitch": 1.5 * MM,
                            "nut_size": 17.0 * MM,
                            "nut_height": 8.0 * MM,
                        },
                    ),
                    _make_metric_entry(
                        "M12_COARSE",
                        "M12 Coarse (P=1.75)",
                        {
                            "head_size": 19.0 * MM,
                            "head_height": 7.5 * MM,
                            "flange_dia": 18.27 * MM,
                            "bit_size": 10.0 * MM,
                            "bit_depth": 6.0 * MM,
                            "shank_length": 12.0 * MM,
                            "thread_length": 24.0 * MM,
                            "major_dia": 12.0 * MM,
                            "minor_dia": 10.106 * MM,
                            "pitch": 1.75 * MM,
                            "nut_size": 19.0 * MM,
                            "nut_height": 10.0 * MM,
                        },
                    ),
                ],
            ),
            (
                "Fine",
                [
                    _make_metric_entry(
                        "M2_FINE",
                        "M2 Fine (P=0.25)",
                        {
                            "head_size": 4.0 * MM,
                            "head_height": 1.4 * MM,
                            "flange_dia": 4.22 * MM,
                            "bit_size": 1.5 * MM,
                            "bit_depth": 1.0 * MM,
                            "shank_length": 0.0 * MM,
                            "thread_length": 4.0 * MM,
                            "major_dia": 2.0 * MM,
                            "minor_dia": 1.729 * MM,
                            "pitch": 0.25 * MM,
                            "nut_size": 4.0 * MM,
                            "nut_height": 1.6 * MM,
                        },
                    ),
                    _make_metric_entry(
                        "M2.5_FINE",
                        "M2.5 Fine (P=0.35)",
                        {
                            "head_size": 4.5 * MM,
                            "head_height": 1.7 * MM,
                            "flange_dia": 4.72 * MM,
                            "bit_size": 2.0 * MM,
                            "bit_depth": 1.25 * MM,
                            "shank_length": 0.0 * MM,
                            "thread_length": 5.0 * MM,
                            "major_dia": 2.5 * MM,
                            "minor_dia": 2.121 * MM,
                            "pitch": 0.35 * MM,
                            "nut_size": 5.0 * MM,
                            "nut_height": 2.0 * MM,
                        },
                    ),
                    _make_metric_entry(
                        "M3_FINE",
                        "M3 Fine (P=0.35)",
                        {
                            "head_size": 5.5 * MM,
                            "head_height": 2.0 * MM,
                            "flange_dia": 5.72 * MM,
                            "bit_size": 2.5 * MM,
                            "bit_depth": 1.5 * MM,
                            "shank_length": 0.0 * MM,
                            "thread_length": 6.0 * MM,
                            "major_dia": 3.0 * MM,
                            "minor_dia": 2.621 * MM,
                            "pitch": 0.35 * MM,
                            "nut_size": 5.5 * MM,
                            "nut_height": 2.4 * MM,
                        },
                    ),
                    _make_metric_entry(
                        "M4_FINE",
                        "M4 Fine (P=0.50)",
                        {
                            "head_size": 7.0 * MM,
                            "head_height": 2.8 * MM,
                            "flange_dia": 7.22 * MM,
                            "bit_size": 3.0 * MM,
                            "bit_depth": 2.0 * MM,
                            "shank_length": 0.0 * MM,
                            "thread_length": 8.0 * MM,
                            "major_dia": 4.0 * MM,
                            "minor_dia": 3.459 * MM,
                            "pitch": 0.5 * MM,
                            "nut_size": 7.0 * MM,
                            "nut_height": 3.2 * MM,
                        },
                    ),
                    _make_metric_entry(
                        "M5_FINE",
                        "M5 Fine (P=0.50)",
                        {
                            "head_size": 8.0 * MM,
                            "head_height": 3.5 * MM,
                            "flange_dia": 8.72 * MM,
                            "bit_size": 4.0 * MM,
                            "bit_depth": 2.5 * MM,
                            "shank_length": 0.0 * MM,
                            "thread_length": 10.0 * MM,
                            "major_dia": 5.0 * MM,
                            "minor_dia": 4.459 * MM,
                            "pitch": 0.5 * MM,
                            "nut_size": 8.0 * MM,
                            "nut_height": 4.0 * MM,
                        },
                    ),
                    _make_metric_entry(
                        "M6_FINE",
                        "M6 Fine (P=0.75)",
                        {
                            "head_size": 10.0 * MM,
                            "head_height": 4.0 * MM,
                            "flange_dia": 10.22 * MM,
                            "bit_size": 5.0 * MM,
                            "bit_depth": 3.0 * MM,
                            "shank_length": 0.0 * MM,
                            "thread_length": 12.0 * MM,
                            "major_dia": 6.0 * MM,
                            "minor_dia": 5.188 * MM,
                            "pitch": 0.75 * MM,
                            "nut_size": 10.0 * MM,
                            "nut_height": 5.0 * MM,
                        },
                    ),
                    _make_metric_entry(
                        "M8_FINE",
                        "M8 Fine (P=1.00)",
                        {
                            "head_size": 13.0 * MM,
                            "head_height": 5.3 * MM,
                            "flange_dia": 13.27 * MM,
                            "bit_size": 6.0 * MM,
                            "bit_depth": 4.0 * MM,
                            "shank_length": 0.0 * MM,
                            "thread_length": 16.0 * MM,
                            "major_dia": 8.0 * MM,
                            "minor_dia": 6.917 * MM,
                            "pitch": 1.0 * MM,
                            "nut_size": 13.0 * MM,
                            "nut_height": 6.5 * MM,
                        },
                    ),
                    _make_metric_entry(
                        "M10_FINE",
                        "M10 Fine (P=1.25)",
                        {
                            "head_size": 17.0 * MM,
                            "head_height": 6.4 * MM,
                            "flange_dia": 16.27 * MM,
                            "bit_size": 8.0 * MM,
                            "bit_depth": 5.0 * MM,
                            "shank_length": 0.0 * MM,
                            "thread_length": 20.0 * MM,
                            "major_dia": 10.0 * MM,
                            "minor_dia": 8.647 * MM,
                            "pitch": 1.25 * MM,
                            "nut_size": 17.0 * MM,
                            "nut_height": 8.0 * MM,
                        },
                    ),
                    _make_metric_entry(
                        "M12_FINE",
                        "M12 Fine (P=1.50)",
                        {
                            "head_size": 19.0 * MM,
                            "head_height": 7.5 * MM,
                            "flange_dia": 18.27 * MM,
                            "bit_size": 10.0 * MM,
                            "bit_depth": 6.0 * MM,
                            "shank_length": 12.0 * MM,
                            "thread_length": 24.0 * MM,
                            "major_dia": 12.0 * MM,
                            "minor_dia": 10.376 * MM,
                            "pitch": 1.5 * MM,
                            "nut_size": 19.0 * MM,
                            "nut_height": 10.0 * MM,
                        },
                    ),
                ],
            ),
        ],
    },
    "IMPERIAL": {
        "label": "Imperial (UNC / UNF / G / PT)",
        "description": "Unified inch threads (60°), G parallel and PT tapered pipe threads (55°, flat approximation)",
        "default_preset": "IMP_1_4_UNC",
        "groups": [
            (
                "UNC (Coarse)",
                [
                    _numbered_uts("UNC", 5, 40),
                    _numbered_uts("UNC", 6, 32),
                    _numbered_uts("UNC", 8, 32),
                    _numbered_uts("UNC", 10, 24),
                    _make_uts_entry(
                        "IMP_1_4_UNC",
                        '1/4"-20 UNC',
                        major_in=0.2500,
                        tpi=20,
                        head_size_in=7 / 16,
                        head_height_in=11 / 64,
                        bit_size_in=3 / 16,
                        bit_depth_in=0.120,
                        nut_size_in=7 / 16,
                        nut_height_in=7 / 32,
                    ),
                    _make_uts_entry(
                        "IMP_5_16_UNC",
                        '5/16"-18 UNC',
                        major_in=0.3125,
                        tpi=18,
                        head_size_in=1 / 2,
                        head_height_in=7 / 32,
                        bit_size_in=1 / 4,
                        bit_depth_in=0.151,
                        nut_size_in=1 / 2,
                        nut_height_in=17 / 64,
                    ),
                    _make_uts_entry(
                        "IMP_3_8_UNC",
                        '3/8"-16 UNC',
                        major_in=0.3750,
                        tpi=16,
                        head_size_in=9 / 16,
                        head_height_in=1 / 4,
                        bit_size_in=5 / 16,
                        bit_depth_in=0.182,
                        nut_size_in=9 / 16,
                        nut_height_in=21 / 64,
                    ),
                    _make_uts_entry(
                        "IMP_7_16_UNC",
                        '7/16"-14 UNC',
                        major_in=0.4375,
                        tpi=14,
                        head_size_in=5 / 8,
                        head_height_in=19 / 64,
                        bit_size_in=3 / 8,
                        bit_depth_in=0.213,
                        nut_size_in=11 / 16,
                        nut_height_in=3 / 8,
                    ),
                    _make_uts_entry(
                        "IMP_1_2_UNC",
                        '1/2"-13 UNC',
                        major_in=0.5000,
                        tpi=13,
                        head_size_in=3 / 4,
                        head_height_in=11 / 32,
                        bit_size_in=3 / 8,
                        bit_depth_in=0.245,
                        nut_size_in=3 / 4,
                        nut_height_in=7 / 16,
                        shank_len_in=0.5,
                    ),
                ],
            ),
            (
                "UNF (Fine)",
                [
                    _numbered_uts("UNF", 5, 44),
                    _numbered_uts("UNF", 6, 40),
                    _numbered_uts("UNF", 8, 36),
                    _numbered_uts("UNF", 10, 32),
                    _make_uts_entry(
                        "IMP_1_4_UNF",
                        '1/4"-28 UNF',
                        major_in=0.2500,
                        tpi=28,
                        head_size_in=7 / 16,
                        head_height_in=11 / 64,
                        bit_size_in=3 / 16,
                        bit_depth_in=0.120,
                        nut_size_in=7 / 16,
                        nut_height_in=7 / 32,
                    ),
                    _make_uts_entry(
                        "IMP_5_16_UNF",
                        '5/16"-24 UNF',
                        major_in=0.3125,
                        tpi=24,
                        head_size_in=1 / 2,
                        head_height_in=7 / 32,
                        bit_size_in=1 / 4,
                        bit_depth_in=0.151,
                        nut_size_in=1 / 2,
                        nut_height_in=17 / 64,
                    ),
                    _make_uts_entry(
                        "IMP_3_8_UNF",
                        '3/8"-24 UNF',
                        major_in=0.3750,
                        tpi=24,
                        head_size_in=9 / 16,
                        head_height_in=1 / 4,
                        bit_size_in=5 / 16,
                        bit_depth_in=0.182,
                        nut_size_in=9 / 16,
                        nut_height_in=21 / 64,
                    ),
                    _make_uts_entry(
                        "IMP_7_16_UNF",
                        '7/16"-20 UNF',
                        major_in=0.4375,
                        tpi=20,
                        head_size_in=5 / 8,
                        head_height_in=19 / 64,
                        bit_size_in=3 / 8,
                        bit_depth_in=0.213,
                        nut_size_in=11 / 16,
                        nut_height_in=3 / 8,
                    ),
                    _make_uts_entry(
                        "IMP_1_2_UNF",
                        '1/2"-20 UNF',
                        major_in=0.5000,
                        tpi=20,
                        head_size_in=3 / 4,
                        head_height_in=11 / 32,
                        bit_size_in=3 / 8,
                        bit_depth_in=0.245,
                        nut_size_in=3 / 4,
                        nut_height_in=7 / 16,
                        shank_len_in=0.5,
                    ),
                ],
            ),
            ("G (BSPP)", [_make_pipe_entry("G", *row) for row in PIPE_SIZES]),
            ("PT (BSPT)", [_make_pipe_entry("PT", *row) for row in PIPE_SIZES]),
        ],
    },
    "BOTTLE": {
        "label": "Bottle Neck",
        "description": "GPI / SPI 400, 410, 415 & 425 continuous-thread finishes and ISBT PET PCO necks",
        "default_preset": "BTL_24_410",
        "groups": [
            (
                "GPI / SPI 400",
                [
                    _make_bottle_entry(
                        "BTL_20_400",
                        "20-400 (8 TPI)",
                        major_mm=19.69,
                        minor_mm=17.55,
                        pitch_mm=25.4 / 8.0,
                        turns=1.0,
                        shank_len_mm=0.94,
                        angle_deg=53.882208368,
                        tilt_deg=17.217287745,
                        root_crest_ratio=1.15789473684,
                        nut_size_mm=23.0,
                    ),
                    _make_bottle_entry(
                        "BTL_22_400",
                        "22-400 (8 TPI)",
                        major_mm=21.69,
                        minor_mm=19.56,
                        pitch_mm=25.4 / 8.0,
                        turns=1.0,
                        shank_len_mm=0.94,
                        angle_deg=54.061115771,
                        tilt_deg=17.261967281,
                        root_crest_ratio=1.15789473684,
                        nut_size_mm=25.0,
                    ),
                    _make_bottle_entry(
                        "BTL_24_400",
                        "24-400 (8 TPI)",
                        major_mm=23.67,
                        minor_mm=21.54,
                        pitch_mm=25.4 / 8.0,
                        turns=1.0,
                        shank_len_mm=1.17,
                        angle_deg=54.061115771,
                        tilt_deg=17.261967281,
                        root_crest_ratio=1.15789473684,
                        nut_size_mm=27.5,
                    ),
                    _make_bottle_entry(
                        "BTL_28_400",
                        "28-400 (6 TPI)",
                        major_mm=27.38,
                        minor_mm=24.99,
                        pitch_mm=25.4 / 6.0,
                        turns=1.0,
                        shank_len_mm=1.17,
                        angle_deg=54.179357456,
                        tilt_deg=17.291417245,
                        root_crest_ratio=1.5,
                        nut_size_mm=31.5,
                    ),
                    _make_bottle_entry(
                        "BTL_38_400",
                        "38-400 (6 TPI)",
                        major_mm=37.19,
                        minor_mm=34.80,
                        pitch_mm=25.4 / 6.0,
                        turns=1.0,
                        shank_len_mm=1.17,
                        angle_deg=54.179357456,
                        tilt_deg=17.291417245,
                        root_crest_ratio=1.5,
                        nut_size_mm=41.5,
                    ),
                ],
            ),
            (
                "GPI / SPI 410",
                [
                    _make_bottle_entry(
                        "BTL_18_410",
                        "18-410 (8 TPI)",
                        major_mm=17.68,
                        minor_mm=15.54,
                        pitch_mm=25.4 / 8.0,
                        turns=1.5,
                        shank_len_mm=0.94,
                        angle_deg=53.882208368,
                        tilt_deg=17.217287745,
                        root_crest_ratio=1.15789473684,
                        nut_size_mm=21.0,
                    ),
                    _make_bottle_entry(
                        "BTL_20_410",
                        "20-410 (8 TPI)",
                        major_mm=19.69,
                        minor_mm=17.55,
                        pitch_mm=25.4 / 8.0,
                        turns=1.5,
                        shank_len_mm=0.94,
                        angle_deg=53.882208368,
                        tilt_deg=17.217287745,
                        root_crest_ratio=1.15789473684,
                        nut_size_mm=23.0,
                    ),
                    _make_bottle_entry(
                        "BTL_22_410",
                        "22-410 (8 TPI)",
                        major_mm=21.69,
                        minor_mm=19.56,
                        pitch_mm=25.4 / 8.0,
                        turns=1.5,
                        shank_len_mm=0.94,
                        angle_deg=54.061115771,
                        tilt_deg=17.261967281,
                        root_crest_ratio=1.15789473684,
                        nut_size_mm=25.0,
                    ),
                    _make_bottle_entry(
                        "BTL_24_410",
                        "24-410 (8 TPI)",
                        major_mm=23.67,
                        minor_mm=21.54,
                        pitch_mm=25.4 / 8.0,
                        turns=1.5,
                        shank_len_mm=1.17,
                        angle_deg=54.061115771,
                        tilt_deg=17.261967281,
                        root_crest_ratio=1.15789473684,
                        nut_size_mm=27.5,
                    ),
                    _make_bottle_entry(
                        "BTL_28_410",
                        "28-410 (6 TPI)",
                        major_mm=27.38,
                        minor_mm=24.99,
                        pitch_mm=25.4 / 6.0,
                        turns=1.5,
                        shank_len_mm=1.17,
                        angle_deg=54.179357456,
                        tilt_deg=17.291417245,
                        root_crest_ratio=1.5,
                        nut_size_mm=31.5,
                    ),
                ],
            ),
            (
                "GPI / SPI 415",
                [
                    _make_bottle_entry(
                        "BTL_13_415",
                        "13-415 (12 TPI)",
                        major_mm=12.90,
                        minor_mm=11.38,
                        pitch_mm=25.4 / 12.0,
                        turns=2.0,
                        shank_len_mm=0.94,
                        angle_deg=53.397217995,
                        tilt_deg=17.095448525,
                        root_crest_ratio=3.40740740741,
                        nut_size_mm=16.0,
                    ),
                    _make_bottle_entry(
                        "BTL_15_415",
                        "15-415 (12 TPI)",
                        major_mm=14.61,
                        minor_mm=13.08,
                        pitch_mm=25.4 / 12.0,
                        turns=2.0,
                        shank_len_mm=0.94,
                        angle_deg=53.147947916,
                        tilt_deg=17.032421530,
                        root_crest_ratio=3.40740740741,
                        nut_size_mm=18.0,
                    ),
                    _make_bottle_entry(
                        "BTL_18_415",
                        "18-415 (8 TPI)",
                        major_mm=17.68,
                        minor_mm=15.54,
                        pitch_mm=25.4 / 8.0,
                        turns=2.0,
                        shank_len_mm=0.94,
                        angle_deg=53.882208368,
                        tilt_deg=17.217287745,
                        root_crest_ratio=1.15789473684,
                        nut_size_mm=21.0,
                    ),
                    _make_bottle_entry(
                        "BTL_20_415",
                        "20-415 (8 TPI)",
                        major_mm=19.69,
                        minor_mm=17.55,
                        pitch_mm=25.4 / 8.0,
                        turns=2.0,
                        shank_len_mm=0.94,
                        angle_deg=53.882208368,
                        tilt_deg=17.217287745,
                        root_crest_ratio=1.15789473684,
                        nut_size_mm=23.0,
                    ),
                    _make_bottle_entry(
                        "BTL_22_415",
                        "22-415 (8 TPI)",
                        major_mm=21.69,
                        minor_mm=19.56,
                        pitch_mm=25.4 / 8.0,
                        turns=2.0,
                        shank_len_mm=0.94,
                        angle_deg=54.061115771,
                        tilt_deg=17.261967281,
                        root_crest_ratio=1.15789473684,
                        nut_size_mm=25.0,
                    ),
                    _make_bottle_entry(
                        "BTL_24_415",
                        "24-415 (8 TPI)",
                        major_mm=23.67,
                        minor_mm=21.54,
                        pitch_mm=25.4 / 8.0,
                        turns=2.0,
                        shank_len_mm=1.17,
                        angle_deg=54.061115771,
                        tilt_deg=17.261967281,
                        root_crest_ratio=1.15789473684,
                        nut_size_mm=27.5,
                    ),
                    _make_bottle_entry(
                        "BTL_28_415",
                        "28-415 (6 TPI)",
                        major_mm=27.38,
                        minor_mm=24.99,
                        pitch_mm=25.4 / 6.0,
                        turns=2.0,
                        shank_len_mm=1.17,
                        angle_deg=54.179357456,
                        tilt_deg=17.291417245,
                        root_crest_ratio=1.5,
                        nut_size_mm=31.5,
                    ),
                ],
            ),
            (
                "GPI / SPI 425",
                [
                    _make_bottle_entry(
                        "BTL_13_425",
                        "13-425 (12 TPI)",
                        major_mm=12.90,
                        minor_mm=11.38,
                        pitch_mm=25.4 / 12.0,
                        turns=2.0,
                        shank_len_mm=0.94,
                        angle_deg=53.397217995,
                        tilt_deg=17.095448525,
                        root_crest_ratio=3.40740740741,
                        nut_size_mm=16.0,
                    ),
                    _make_bottle_entry(
                        "BTL_15_425",
                        "15-425 (12 TPI)",
                        major_mm=14.61,
                        minor_mm=13.08,
                        pitch_mm=25.4 / 12.0,
                        turns=2.0,
                        shank_len_mm=0.94,
                        angle_deg=53.147947916,
                        tilt_deg=17.032421530,
                        root_crest_ratio=3.40740740741,
                        nut_size_mm=18.0,
                    ),
                ],
            ),
            (
                "ISBT PET",
                [
                    _make_bottle_entry(
                        "BTL_PCO_1881",
                        "PCO 1881 (28mm, P=2.70)",
                        major_mm=27.40,
                        minor_mm=24.20,
                        pitch_mm=2.70,
                        turns=1.5,
                        shank_len_mm=1.70,
                        angle_deg=28.873589304,
                        tilt_deg=9.877996119,
                        root_crest_ratio=1.28333333333,
                        nut_size_mm=31.0,
                        flange_dia_mm=33.0,
                    ),
                    _make_bottle_entry(
                        "BTL_PCO_1810",
                        "PCO 1810 (28mm, P=3.18)",
                        major_mm=27.43,
                        minor_mm=24.51,
                        pitch_mm=25.4 / 8.0,
                        turns=2.0,
                        shank_len_mm=1.70,
                        angle_deg=40.796862970,
                        tilt_deg=13.608616211,
                        root_crest_ratio=1.22807017544,
                        nut_size_mm=31.0,
                        flange_dia_mm=33.0,
                    ),
                    _make_bottle_entry(
                        "BTL_30_25",
                        "30/25 (30mm, P=2.70)",
                        major_mm=29.50,
                        minor_mm=27.50,
                        pitch_mm=2.70,
                        turns=1.5,
                        shank_len_mm=1.50,
                        angle_deg=43.134343960,
                        tilt_deg=14.296935128,
                        root_crest_ratio=1.28333333333,
                        nut_size_mm=32.5,
                        flange_dia_mm=33.0,
                    ),
                ],
            ),
        ],
    },
}

DEFAULT_CATEGORY_ID = "METRIC"
DEFAULT_PRESET_ID = PRESET_CATEGORIES[DEFAULT_CATEGORY_ID]["default_preset"]

# Derived flat lookup table (single source of truth is PRESET_CATEGORIES)
PRESETS: dict[str, dict] = {}
for _cat_id, _cat in PRESET_CATEGORIES.items():
    for _group_label, _entries in _cat["groups"]:
        for _entry in _entries:
            PRESETS[_entry["id"]] = {
                "id": _entry["id"],
                "label": _entry["label"],
                "category": _cat_id,
                "group": _group_label,
                "dimensions": _entry["dimensions"],
                "bolt_forward_height": _entry["bolt_forward_height"],
                "nut_forward_height": _entry["nut_forward_height"],
                "profile": _entry["profile"],
            }

# Non-size defaults restored when doing a full Reset
COMMON_DEFAULTS: dict[str, object] = {
    "head_type": "Cap",
    "head_sides": 6,
    "countersink_angle": 1.5707963268,  # 90 deg
    "bit_type": "None",
    "bit_sides": 6,
    "security_pin": False,
    "nut_type": "Cap",
    "nut_sides": 6,
    "backward_height": 0.0,
    "end_length_ratio": DEFAULT_END_RATIO,
    **ISO_60_PROFILE,
    "crest_chamfer": 0.0,
    "end_phase_offset": 0.0,
    "clearance": 0.0,
    "div_count": 36,
    "smooth_angle": 0.610865238,  # 35 deg
}

# Module-level caches required by Blender dynamic EnumProperty items callbacks
_CATEGORY_ENUM_CACHE: list[tuple[str, str, str]] = [
    (cat_id, cat["label"], cat["description"]) for cat_id, cat in PRESET_CATEGORIES.items()
]
_PRESET_ENUM_CACHE: dict[str, list[tuple[str, str, str]]] = {}


def category_enum_items() -> list[tuple[str, str, str]]:
    return _CATEGORY_ENUM_CACHE


def preset_enum_items_for_category(category_id: str) -> list[tuple[str, str, str]]:
    if category_id not in _PRESET_ENUM_CACHE:
        cat = PRESET_CATEGORIES.get(category_id) or PRESET_CATEGORIES[DEFAULT_CATEGORY_ID]
        items: list[tuple[str, str, str]] = []
        for group_label, entries in cat["groups"]:
            items.append(("", group_label, ""))
            for entry in entries:
                items.append((entry["id"], entry["label"], f"Apply {entry['label']} dimensions"))
        _PRESET_ENUM_CACHE[category_id] = items
    return _PRESET_ENUM_CACHE[category_id]


def get_category_default_preset(category_id: str) -> str:
    cat = PRESET_CATEGORIES.get(category_id)
    return cat["default_preset"] if cat is not None else DEFAULT_PRESET_ID
