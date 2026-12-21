# SPDX-License-Identifier: GPL-3.0-or-later
"""Hierarchical thread presets: ISO Metric, Imperial UTS (UNC/UNF), and Bottle Necks (GPI/SPI & ISBT).

All physical dimensions are stored in meters and divided by the active unit_scale
when applied to a Geometry Nodes modifier. Dimensionless thread profile parameters
are stored separately under `profile` so they are never scaled by unit_scale.
"""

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
DEFAULT_END_THICKNESS_PITCH_RATIO = 0.65

ISO_60_PROFILE: dict[str, object] = {
    "crest_percent": 12.5,
    "root_percent": 25.0,
    "upper_flank_ratio": 0.5,
    "depth_runout": DEFAULT_DEPTH_RUNOUT,
    "width_runout": DEFAULT_WIDTH_RUNOUT,
}


def _make_metric_entry(preset_id: str, label: str, dimensions: dict[str, float]) -> dict:
    dims = dict(dimensions)
    bolt_h = dims.pop("thread_length")
    nut_h = dims.pop("nut_height")
    dims["end_thickness"] = dims["pitch"] * DEFAULT_END_THICKNESS_PITCH_RATIO
    dims["cap_thickness"] = max((dims["nut_size"] - dims["major_dia"]) * 0.5, nut_h * 0.25)
    return {
        "id": preset_id,
        "label": label,
        "dimensions": dims,
        "bolt_thread_height": bolt_h,
        "nut_thread_height": nut_h,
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
            "end_thickness": p * DEFAULT_END_THICKNESS_PITCH_RATIO,
            "nut_size": nut_s,
            "cap_thickness": max((nut_s - d) * 0.5, nut_h * 0.25),
        },
        "bolt_thread_height": bolt_h,
        "nut_thread_height": nut_h,
        "profile": ISO_60_PROFILE,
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
    crest_pct: float,
    root_pct: float,
    nut_size_mm: float,
    flange_dia_mm: float | None = None,
    upper_flank_ratio: float = 0.15,
    depth_runout: float = 0.8,
    width_runout: float = 0.5,
) -> dict:
    """Build a GPI/SPI or ISBT PET bottle neck finish preset with heights derived from standard turns."""
    crest_frac = crest_pct / 100.0
    root_frac = root_pct / 100.0
    flank_total = max(1.0 - crest_frac - root_frac, 0.02)
    upper_flank_frac = flank_total * upper_flank_ratio
    lower_flank_frac = flank_total * (1.0 - upper_flank_ratio)
    c_off_int = crest_frac + lower_flank_frac + root_frac * 0.5
    top_extent = max(c_off_int, upper_flank_frac + crest_frac * 0.5)
    bot_extent = max(lower_flank_frac + crest_frac * 0.5, upper_flank_frac + root_frac * 0.5)
    profile_span = top_extent + bot_extent
    thread_h_mm = (turns + profile_span + THREAD_TRANS_MARGIN) * pitch_mm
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
            "end_thickness": pitch_mm * DEFAULT_END_THICKNESS_PITCH_RATIO * MM,
            "nut_size": nut_size_mm * MM,
            "cap_thickness": cap_thickness_mm * MM,
        },
        "bolt_thread_height": thread_h_mm * MM,
        "nut_thread_height": thread_h_mm * MM,
        "profile": {
            "crest_percent": crest_pct,
            "root_percent": root_pct,
            "upper_flank_ratio": upper_flank_ratio,
            "depth_runout": depth_runout,
            "width_runout": width_runout,
        },
    }


# Hierarchical source of truth: Category -> [(Group Label, [Preset Entry, ...]), ...]
PRESET_CATEGORIES: dict[str, dict] = {
    "METRIC": {
        "label": "Metric (ISO)",
        "description": "ISO 4014 / 4017 / 4762 / 724 metric screw threads",
        "default_preset": "M6_COARSE",
        "default_head_type": "Hex",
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
        "label": "Imperial (UNC / UNF)",
        "description": "ASME B1.1 / B18.2.1 / B18.2.2 / B18.3 / B18.6.3 unified inch threads",
        "default_preset": "IMP_1_4_UNC",
        "default_head_type": "Hex",
        "groups": [
            (
                "UNC (Coarse)",
                [
                    _make_uts_entry(
                        "IMP_6_32_UNC",
                        "#6-32 UNC",
                        major_in=0.1380,
                        tpi=32,
                        head_size_in=0.250,
                        head_height_in=0.093,
                        bit_size_in=7 / 64,
                        bit_depth_in=0.064,
                        nut_size_in=5 / 16,
                        nut_height_in=0.114,
                    ),
                    _make_uts_entry(
                        "IMP_8_32_UNC",
                        "#8-32 UNC",
                        major_in=0.1640,
                        tpi=32,
                        head_size_in=0.250,
                        head_height_in=0.110,
                        bit_size_in=9 / 64,
                        bit_depth_in=0.077,
                        nut_size_in=11 / 32,
                        nut_height_in=0.130,
                    ),
                    _make_uts_entry(
                        "IMP_10_24_UNC",
                        "#10-24 UNC",
                        major_in=0.1900,
                        tpi=24,
                        head_size_in=5 / 16,
                        head_height_in=0.120,
                        bit_size_in=5 / 32,
                        bit_depth_in=0.090,
                        nut_size_in=3 / 8,
                        nut_height_in=0.130,
                    ),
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
                    _make_uts_entry(
                        "IMP_10_32_UNF",
                        "#10-32 UNF",
                        major_in=0.1900,
                        tpi=32,
                        head_size_in=5 / 16,
                        head_height_in=0.120,
                        bit_size_in=5 / 32,
                        bit_depth_in=0.090,
                        nut_size_in=3 / 8,
                        nut_height_in=0.130,
                    ),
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
        ],
    },
    "BOTTLE": {
        "label": "Bottle Neck",
        "description": "GPI / SPI 400, 410, 415 & 425 continuous-thread finishes and ISBT PET PCO necks",
        "default_preset": "BTL_24_410",
        "default_head_type": "None",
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
                        crest_pct=28.5,
                        root_pct=33.0,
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
                        crest_pct=28.5,
                        root_pct=33.0,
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
                        crest_pct=28.5,
                        root_pct=33.0,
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
                        crest_pct=27.0,
                        root_pct=40.5,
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
                        crest_pct=27.0,
                        root_pct=40.5,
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
                        crest_pct=28.5,
                        root_pct=33.0,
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
                        crest_pct=28.5,
                        root_pct=33.0,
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
                        crest_pct=28.5,
                        root_pct=33.0,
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
                        crest_pct=28.5,
                        root_pct=33.0,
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
                        crest_pct=27.0,
                        root_pct=40.5,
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
                        crest_pct=13.5,
                        root_pct=46.0,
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
                        crest_pct=13.5,
                        root_pct=46.0,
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
                        crest_pct=28.5,
                        root_pct=33.0,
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
                        crest_pct=28.5,
                        root_pct=33.0,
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
                        crest_pct=28.5,
                        root_pct=33.0,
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
                        crest_pct=28.5,
                        root_pct=33.0,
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
                        crest_pct=27.0,
                        root_pct=40.5,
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
                        crest_pct=13.5,
                        root_pct=46.0,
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
                        crest_pct=13.5,
                        root_pct=46.0,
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
                        crest_pct=30.0,
                        root_pct=38.5,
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
                        crest_pct=28.5,
                        root_pct=35.0,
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
                        crest_pct=30.0,
                        root_pct=38.5,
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
                "default_head_type": _cat["default_head_type"],
                "dimensions": _entry["dimensions"],
                "bolt_thread_height": _entry["bolt_thread_height"],
                "nut_thread_height": _entry["nut_thread_height"],
                "profile": _entry["profile"],
            }

# Non-size defaults restored when doing a full Reset
COMMON_DEFAULTS: dict[str, object] = {
    "model_type": "Bolt",
    "head_type": "Hex",
    "head_sides": 6,
    "countersink_angle": 1.5707963268,  # 90 deg
    "bit_type": "None",
    "bit_sides": 6,
    "security_pin": False,
    "nut_type": "Hex",
    "nut_sides": 6,
    "extra_height": 0.0,
    "crest_percent": 12.5,
    "root_percent": 25.0,
    "upper_flank_ratio": 0.5,
    "depth_runout": DEFAULT_DEPTH_RUNOUT,
    "crest_chamfer": 0.0,
    "width_runout": DEFAULT_WIDTH_RUNOUT,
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
