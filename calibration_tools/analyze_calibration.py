"""
Analyze calibration_sequence.py output.

This script is dependency-free on purpose: it uses only the Python standard
library so it can run anywhere the project can run.

Example:
    python calibration_tools/analyze_calibration.py calibration_runs/calibration_20260523_120000
"""

from __future__ import annotations

import argparse
import cmath
import csv
import json
import math
from pathlib import Path


COMPONENTS = ["CoilX_mT", "CoilY_mT", "CoilZ_mT"]
STATIC_FACTOR_BY_AXIS = {
    "+X": "xP",
    "-X": "xM",
    "+Y": "yP",
    "-Y": "yM",
    "+Z": "z",
    "-Z": "z",
}
COIL_EXPECTED_AXIS = {
    "xp": (1.0, 0.0, 0.0),
    "xm": (-1.0, 0.0, 0.0),
    "yp": (0.0, 1.0, 0.0),
    "ym": (0.0, -1.0, 0.0),
    "z": (0.0, 0.0, 1.0),
}
COIL_OUTPUT_SHARE = {
    "xp": 0.5,
    "xm": 0.5,
    "yp": 0.5,
    "ym": 0.5,
    "z": 1.0,
}
ROTATION_PLANE_COMPONENTS = {
    "X": ("Y", "Z"),
    "Y": ("Z", "X"),
    "Z": ("Y", "X"),
}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Analyze magnetic calibration run CSV data.")
    parser.add_argument("run_dir", help="Run directory created by calibration_sequence.py")
    parser.add_argument(
        "--max-command-mt",
        type=float,
        default=None,
        help="Maximum field command used when generating compensation recommendations.",
    )
    return parser.parse_args()


def read_table(path: Path) -> list[dict]:
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def write_table(path: Path, rows: list[dict], fields: list[str]) -> None:
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def read_trial_csv(path: Path) -> dict[str, list[float]]:
    columns: dict[str, list[float]] = {}
    with path.open(newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            for key, value in row.items():
                columns.setdefault(key, []).append(float(value))
    return columns


def mean(values: list[float]) -> float:
    return sum(values) / len(values) if values else float("nan")


def median(values: list[float]) -> float:
    if not values:
        return float("nan")
    ordered = sorted(values)
    n = len(ordered)
    mid = n // 2
    if n % 2:
        return ordered[mid]
    return 0.5 * (ordered[mid - 1] + ordered[mid])


def percentile(values: list[float], pct: float) -> float:
    if not values:
        return float("nan")
    ordered = sorted(values)
    idx = (len(ordered) - 1) * pct / 100.0
    lo = int(math.floor(idx))
    hi = int(math.ceil(idx))
    if lo == hi:
        return ordered[lo]
    return ordered[lo] * (hi - idx) + ordered[hi] * (idx - lo)


def stddev(values: list[float]) -> float:
    if len(values) < 2:
        return 0.0
    m = mean(values)
    return math.sqrt(sum((v - m) ** 2 for v in values) / (len(values) - 1))


def dot(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a: tuple[float, float, float], b: tuple[float, float, float]) -> tuple[float, float, float]:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def norm(v: tuple[float, float, float]) -> float:
    return math.sqrt(dot(v, v))


def normalize(v: tuple[float, float, float]) -> tuple[float, float, float]:
    mag = norm(v)
    if mag < 1e-12:
        return (0.0, 0.0, 0.0)
    return (v[0] / mag, v[1] / mag, v[2] / mag)


def basis_from_axis(axis: tuple[float, float, float]) -> tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]:
    n = normalize(axis)
    helper = (1.0, 0.0, 0.0) if abs(n[0]) < 0.9 else (0.0, 0.0, 1.0)
    u = normalize(cross(n, helper))
    if norm(u) < 1e-12:
        u = (1.0, 0.0, 0.0)
    v = cross(n, u)
    return n, u, v


def unwrap(phases: list[float]) -> list[float]:
    if not phases:
        return []
    out = [phases[0]]
    offset = 0.0
    prev = phases[0]
    for phase in phases[1:]:
        delta = phase - prev
        if delta > math.pi:
            offset -= 2.0 * math.pi
        elif delta < -math.pi:
            offset += 2.0 * math.pi
        out.append(phase + offset)
        prev = phase
    return out


def linear_slope(x: list[float], y: list[float]) -> float | None:
    if len(x) < 2 or len(x) != len(y):
        return None
    mx = mean(x)
    my = mean(y)
    denom = sum((xi - mx) ** 2 for xi in x)
    if denom <= 0:
        return None
    return sum((xi - mx) * (yi - my) for xi, yi in zip(x, y)) / denom


def solve_3x3(matrix: list[list[float]], values: list[float]) -> list[float] | None:
    augmented = [row[:] + [value] for row, value in zip(matrix, values)]
    for pivot in range(3):
        best_row = max(range(pivot, 3), key=lambda row: abs(augmented[row][pivot]))
        if abs(augmented[best_row][pivot]) < 1e-12:
            return None
        augmented[pivot], augmented[best_row] = augmented[best_row], augmented[pivot]
        scale = augmented[pivot][pivot]
        augmented[pivot] = [value / scale for value in augmented[pivot]]
        for row in range(3):
            if row == pivot:
                continue
            factor = augmented[row][pivot]
            augmented[row] = [
                value - factor * pivot_value
                for value, pivot_value in zip(augmented[row], augmented[pivot])
            ]
    return [augmented[row][3] for row in range(3)]


def harmonic_coefficient(t: list[float], values: list[float], hz: float) -> complex | None:
    """Fit y = a*cos(wt) + b*sin(wt) + offset and return a - j*b."""
    if len(t) < 4 or len(t) != len(values) or hz <= 0:
        return None
    omega = 2.0 * math.pi * hz
    cos_values = [math.cos(omega * value) for value in t]
    sin_values = [math.sin(omega * value) for value in t]
    n = float(len(t))
    matrix = [
        [
            sum(value * value for value in cos_values),
            sum(a * b for a, b in zip(cos_values, sin_values)),
            sum(cos_values),
        ],
        [
            sum(a * b for a, b in zip(cos_values, sin_values)),
            sum(value * value for value in sin_values),
            sum(sin_values),
        ],
        [sum(cos_values), sum(sin_values), n],
    ]
    rhs = [
        sum(a * b for a, b in zip(cos_values, values)),
        sum(a * b for a, b in zip(sin_values, values)),
        sum(values),
    ]
    coefficients = solve_3x3(matrix, rhs)
    if coefficients is None:
        return None
    return complex(coefficients[0], -coefficients[1])


def wrap_phase_radians(value: float) -> float:
    return (value + math.pi) % (2.0 * math.pi) - math.pi


def circular_mean_radians(values: list[float]) -> float | None:
    if not values:
        return None
    real = sum(math.cos(value) for value in values)
    imag = sum(math.sin(value) for value in values)
    if abs(real) < 1e-12 and abs(imag) < 1e-12:
        return None
    return math.atan2(imag, real)


def zero_cross_frequency(t: list[float], y: list[float]) -> float | None:
    if len(t) < 3:
        return None
    center = mean(y)
    yc = [v - center for v in y]
    crossings = []
    for i in range(1, len(yc)):
        if yc[i - 1] < 0.0 <= yc[i]:
            dy = yc[i] - yc[i - 1]
            frac = 0.0 if abs(dy) < 1e-12 else -yc[i - 1] / dy
            crossings.append(t[i - 1] + frac * (t[i] - t[i - 1]))
    if len(crossings) < 2:
        return None
    periods = [b - a for a, b in zip(crossings, crossings[1:]) if b > a]
    if not periods:
        return None
    return 1.0 / mean(periods)


def trim_edges(columns: dict[str, list[float]], trim_fraction: float = 0.05) -> dict[str, list[float]]:
    if not columns or "t_s" not in columns:
        return columns
    n = len(columns["t_s"])
    trim = int(n * trim_fraction)
    if n - 2 * trim < 10:
        return columns
    return {key: values[trim : n - trim] for key, values in columns.items()}


def baseline_offset(run_dir: Path, manifest: list[dict]) -> dict[str, float]:
    baseline_rows = [row for row in manifest if row["mode"] == "baseline"]
    if not baseline_rows:
        return {component: 0.0 for component in COMPONENTS}
    data = trim_edges(read_trial_csv(run_dir / baseline_rows[0]["file"]))
    return {component: mean(data.get(component, [0.0])) for component in COMPONENTS}


def subtract_baseline(data: dict[str, list[float]], baseline: dict[str, float]) -> list[tuple[float, float, float]]:
    n = len(data.get("t_s", []))
    vectors = []
    for i in range(n):
        vectors.append(
            (
                data["CoilX_mT"][i] - baseline["CoilX_mT"],
                data["CoilY_mT"][i] - baseline["CoilY_mT"],
                data["CoilZ_mT"][i] - baseline["CoilZ_mT"],
            )
        )
    return vectors


def analyze_static_trial(run_dir: Path, row: dict, baseline: dict[str, float]) -> dict:
    data = trim_edges(read_trial_csv(run_dir / row["file"]))
    vectors = subtract_baseline(data, baseline)
    axis = normalize((float(row["axis_x"]), float(row["axis_y"]), float(row["axis_z"])))
    amp = float(row["amp_mT"])

    mean_vec = (
        mean([v[0] for v in vectors]),
        mean([v[1] for v in vectors]),
        mean([v[2] for v in vectors]),
    )
    primary = dot(mean_vec, axis)
    cross_vec = (
        mean_vec[0] - primary * axis[0],
        mean_vec[1] - primary * axis[1],
        mean_vec[2] - primary * axis[2],
    )
    mean_mag = mean([norm(v) for v in vectors])
    factor_name = STATIC_FACTOR_BY_AXIS.get(row["axis_label"], "")
    current_factor = float(row.get(f"cal_{factor_name}", "nan")) if factor_name else float("nan")
    suggested_factor = (
        current_factor * amp / primary
        if factor_name and amp > 0 and primary > 0.05 * amp
        else float("nan")
    )

    return {
        "trial_id": row["trial_id"],
        "axis": row["axis_label"],
        "amp_cmd_mT": f"{amp:.6g}",
        "mean_x_mT": f"{mean_vec[0]:.6g}",
        "mean_y_mT": f"{mean_vec[1]:.6g}",
        "mean_z_mT": f"{mean_vec[2]:.6g}",
        "primary_mT": f"{primary:.6g}",
        "mean_mag_mT": f"{mean_mag:.6g}",
        "gain_primary": f"{primary / amp:.6g}" if amp else "",
        "cross_axis_mT": f"{norm(cross_vec):.6g}",
        "cross_axis_pct": f"{100.0 * norm(cross_vec) / amp:.6g}" if amp else "",
        "std_primary_mT": f"{stddev([dot(v, axis) for v in vectors]):.6g}",
        "factor_name": factor_name,
        "current_factor": f"{current_factor:.6g}",
        "suggested_factor": f"{suggested_factor:.6g}",
        "samples": len(vectors),
    }


def analyze_individual_coil_trial(run_dir: Path, row: dict, baseline: dict[str, float]) -> dict:
    data = trim_edges(read_trial_csv(run_dir / row["file"]))
    vectors = subtract_baseline(data, baseline)
    channel = row["coil_channel"].lower()
    current_a = float(row["current_A"])
    expected_axis = COIL_EXPECTED_AXIS[channel]
    mean_vec = (
        mean([v[0] for v in vectors]),
        mean([v[1] for v in vectors]),
        mean([v[2] for v in vectors]),
    )
    primary = dot(mean_vec, expected_axis)
    cross_vec = (
        mean_vec[0] - primary * expected_axis[0],
        mean_vec[1] - primary * expected_axis[1],
        mean_vec[2] - primary * expected_axis[2],
    )
    gain = primary / current_a if abs(current_a) > 1e-12 else float("nan")

    return {
        "trial_id": row["trial_id"],
        "coil_channel": channel,
        "current_A": f"{current_a:.6g}",
        "mean_x_mT": f"{mean_vec[0]:.6g}",
        "mean_y_mT": f"{mean_vec[1]:.6g}",
        "mean_z_mT": f"{mean_vec[2]:.6g}",
        "primary_mT": f"{primary:.6g}",
        "gain_mT_per_A": f"{gain:.6g}",
        "cross_axis_mT": f"{norm(cross_vec):.6g}",
        "cross_axis_pct_primary": (
            f"{100.0 * norm(cross_vec) / abs(primary):.6g}" if abs(primary) > 1e-12 else ""
        ),
        "std_primary_mT": f"{stddev([dot(v, expected_axis) for v in vectors]):.6g}",
        "samples": len(vectors),
    }


def summarize_individual_coils(trial_rows: list[dict]) -> tuple[list[dict], dict[str, float]]:
    groups: dict[str, list[dict]] = {}
    for row in trial_rows:
        groups.setdefault(row["coil_channel"], []).append(row)

    summary = []
    recommended = {}
    for channel, rows in groups.items():
        currents = [float(row["current_A"]) for row in rows]
        primary = [float(row["primary_mT"]) for row in rows]
        denom = sum(value * value for value in currents)
        slope = sum(current * field for current, field in zip(currents, primary)) / denom
        residuals = [field - slope * current for current, field in zip(currents, primary)]
        rms_residual = math.sqrt(mean([value * value for value in residuals]))
        amps_per_mt_single = 1.0 / slope if slope > 0 else float("nan")
        firmware_factor = COIL_OUTPUT_SHARE[channel] / slope if slope > 0 else float("nan")
        recommended[channel] = firmware_factor
        summary.append(
            {
                "coil_channel": channel,
                "expected_axis": {
                    "xp": "+X",
                    "xm": "-X",
                    "yp": "+Y",
                    "ym": "-Y",
                    "z": "+Z",
                }[channel],
                "num_trials": len(rows),
                "gain_mT_per_A_fit": f"{slope:.6g}",
                "amps_per_mT_single_coil": f"{amps_per_mt_single:.6g}",
                "field_share_in_paired_command": f"{COIL_OUTPUT_SHARE[channel]:.6g}",
                "recommended_firmware_factor": f"{firmware_factor:.6g}",
                "fit_rms_residual_mT": f"{rms_residual:.6g}",
            }
        )
    return summary, recommended


def analyze_dynamic_trial(run_dir: Path, row: dict, baseline: dict[str, float]) -> dict:
    data = trim_edges(read_trial_csv(run_dir / row["file"]))
    t0 = data["t_s"][0] if data.get("t_s") else 0.0
    t = [value - t0 for value in data.get("t_s", [])]
    vectors = subtract_baseline(data, baseline)
    axis = (float(row["axis_x"]), float(row["axis_y"]), float(row["axis_z"]))
    n_axis, u_axis, v_axis = basis_from_axis(axis)
    amp_cmd = float(row["amp_mT"])
    hz_cmd = float(row["hz"])

    u_comp = [dot(v, u_axis) for v in vectors]
    v_comp = [dot(v, v_axis) for v in vectors]
    axis_comp = [dot(v, n_axis) for v in vectors]
    plane_mag = [math.sqrt(u * u + v * v) for u, v in zip(u_comp, v_comp)]
    total_mag = [norm(v) for v in vectors]

    phases = unwrap([math.atan2(v, u) for u, v in zip(u_comp, v_comp)])
    slope = linear_slope(t, phases)
    angle_freq = abs(slope) / (2.0 * math.pi) if slope is not None else None
    dominant = u_comp if stddev(u_comp) >= stddev(v_comp) else v_comp
    zero_freq = zero_cross_frequency(t, dominant)
    actual_freq = angle_freq if angle_freq and angle_freq > 0 else zero_freq

    duration = t[-1] - t[0] if len(t) >= 2 else 0.0
    sample_rate = (len(t) - 1) / duration if duration > 0 else float("nan")
    gain = median(plane_mag) / amp_cmd if amp_cmd else float("nan")
    freq_ratio = actual_freq / hz_cmd if actual_freq and hz_cmd else float("nan")
    u_amp_pk = 0.5 * (percentile(u_comp, 99.0) - percentile(u_comp, 1.0))
    v_amp_pk = 0.5 * (percentile(v_comp, 99.0) - percentile(v_comp, 1.0))
    u_axis_label, v_axis_label = ROTATION_PLANE_COMPONENTS.get(
        row["axis_label"], ("", "")
    )
    major_amp_pk = max(u_amp_pk, v_amp_pk)
    minor_amp_pk = min(u_amp_pk, v_amp_pk)
    circularity_ratio = minor_amp_pk / major_amp_pk if major_amp_pk > 0 else float("nan")
    relative_phase_v_minus_u_deg = ""
    if row["waveform"] == "sinusoid":
        u_harmonic = harmonic_coefficient(t, u_comp, hz_cmd)
        v_harmonic = harmonic_coefficient(t, v_comp, hz_cmd)
        if (
            u_harmonic is not None
            and v_harmonic is not None
            and abs(u_harmonic) > 1e-12
        ):
            # Ideal u is cos(phase), while ideal v is sin(phase) = -j*cos(phase).
            # Dividing out -j leaves only the physical-axis response difference.
            response_ratio = (v_harmonic / complex(0.0, -1.0)) / u_harmonic
            relative_phase_v_minus_u_deg = f"{math.degrees(cmath.phase(response_ratio)):.6g}"

    return {
        "trial_id": row["trial_id"],
        "waveform": row["waveform"],
        "axis": row["axis_label"],
        "amp_cmd_mT": f"{amp_cmd:.6g}",
        "hz_cmd": f"{hz_cmd:.6g}",
        "actual_freq_hz": f"{actual_freq:.6g}" if actual_freq else "",
        "angle_freq_hz": f"{angle_freq:.6g}" if angle_freq else "",
        "zero_cross_freq_hz": f"{zero_freq:.6g}" if zero_freq else "",
        "freq_ratio": f"{freq_ratio:.6g}",
        "freq_error_pct": f"{100.0 * (freq_ratio - 1.0):.6g}" if not math.isnan(freq_ratio) else "",
        "plane_mag_mean_mT": f"{mean(plane_mag):.6g}",
        "plane_mag_median_mT": f"{median(plane_mag):.6g}",
        "plane_mag_p95_mT": f"{percentile(plane_mag, 95.0):.6g}",
        "plane_mag_max_mT": f"{max(plane_mag):.6g}" if plane_mag else "",
        "total_mag_max_mT": f"{max(total_mag):.6g}" if total_mag else "",
        "gain_median": f"{gain:.6g}",
        "u_component_axis": u_axis_label,
        "v_component_axis": v_axis_label,
        "basis_u_x": f"{u_axis[0]:.6g}",
        "basis_u_y": f"{u_axis[1]:.6g}",
        "basis_u_z": f"{u_axis[2]:.6g}",
        "basis_v_x": f"{v_axis[0]:.6g}",
        "basis_v_y": f"{v_axis[1]:.6g}",
        "basis_v_z": f"{v_axis[2]:.6g}",
        "u_amp_pk_mT": f"{u_amp_pk:.6g}",
        "v_amp_pk_mT": f"{v_amp_pk:.6g}",
        "u_gain_pk": f"{u_amp_pk / amp_cmd:.6g}",
        "v_gain_pk": f"{v_amp_pk / amp_cmd:.6g}",
        "circularity_ratio": f"{circularity_ratio:.6g}",
        "ellipticity_error_pct": f"{100.0 * (1.0 - circularity_ratio):.6g}",
        "relative_phase_v_minus_u_deg": relative_phase_v_minus_u_deg,
        "axis_leakage_rms_mT": f"{math.sqrt(mean([x * x for x in axis_comp])):.6g}",
        "sample_rate_hz": f"{sample_rate:.6g}",
        "samples": len(t),
    }


def recommended_static_factors(static_rows: list[dict]) -> dict:
    grouped: dict[str, list[float]] = {}
    current: dict[str, float] = {}
    for row in static_rows:
        factor = row["factor_name"]
        if not factor:
            continue
        try:
            suggestion = float(row["suggested_factor"])
            cur = float(row["current_factor"])
        except ValueError:
            continue
        if math.isfinite(suggestion):
            grouped.setdefault(factor, []).append(suggestion)
            current[factor] = cur

    results = {}
    for factor, values in grouped.items():
        results[factor] = {
            "current": current.get(factor),
            "recommended_median": median(values),
            "recommended_mean": mean(values),
            "num_trials": len(values),
        }
    return results


def hardware_limits(dynamic_rows: list[dict]) -> list[dict]:
    groups: dict[tuple[str, str, str], list[dict]] = {}
    for row in dynamic_rows:
        key = (row["waveform"], row["axis"], row["amp_cmd_mT"])
        groups.setdefault(key, []).append(row)

    out = []
    for (waveform, axis, amp), rows in groups.items():
        sorted_rows = sorted(rows, key=lambda r: float(r["hz_cmd"]))
        max_gain90 = None
        max_gain70 = None
        max_freq5 = None
        for row in sorted_rows:
            hz = float(row["hz_cmd"])
            gain = float(row["gain_median"]) if row["gain_median"] else float("nan")
            freq_err = abs(float(row["freq_error_pct"])) if row["freq_error_pct"] else float("inf")
            if math.isfinite(gain) and gain >= 0.9:
                max_gain90 = hz
            if math.isfinite(gain) and gain >= 0.7:
                max_gain70 = hz
            if freq_err <= 5.0:
                max_freq5 = hz
        out.append(
            {
                "waveform": waveform,
                "axis": axis,
                "amp_cmd_mT": amp,
                "max_hz_gain_ge_0p9": "" if max_gain90 is None else max_gain90,
                "max_hz_gain_ge_0p7": "" if max_gain70 is None else max_gain70,
                "max_hz_freq_error_le_5pct": "" if max_freq5 is None else max_freq5,
            }
        )
    return out


def finite_float(value: str) -> float | None:
    try:
        parsed = float(value)
    except (TypeError, ValueError):
        return None
    return parsed if math.isfinite(parsed) else None


def interpolate_first_drop(rows: list[dict], threshold: float) -> float | None:
    points = []
    for row in rows:
        hz = finite_float(row.get("hz_cmd", ""))
        gain = finite_float(row.get("gain_median", ""))
        if hz is not None and gain is not None:
            points.append((hz, gain))
    points.sort()
    if not points:
        return None

    previous_hz, previous_gain = points[0]
    if previous_gain < threshold:
        return previous_hz

    for hz, gain in points[1:]:
        if gain < threshold <= previous_gain:
            dg = gain - previous_gain
            if abs(dg) < 1e-12:
                return hz
            frac = (threshold - previous_gain) / dg
            return previous_hz + frac * (hz - previous_hz)
        previous_hz, previous_gain = hz, gain
    return None


def bandwidth_summary(dynamic_rows: list[dict], ref_max_hz: float = 250.0) -> list[dict]:
    groups: dict[tuple[str, str, str], list[dict]] = {}
    for row in dynamic_rows:
        key = (row["waveform"], row["axis"], row["amp_cmd_mT"])
        groups.setdefault(key, []).append(row)

    summaries = []
    for (waveform, axis, amp), rows in groups.items():
        rows = sorted(rows, key=lambda r: float(r["hz_cmd"]))
        ref_candidates = [
            float(row["gain_median"])
            for row in rows
            if finite_float(row["gain_median"]) is not None
            and finite_float(row["hz_cmd"]) is not None
            and float(row["hz_cmd"]) <= ref_max_hz
        ]
        if not ref_candidates:
            ref_candidates = [
                float(row["gain_median"])
                for row in rows
                if finite_float(row["gain_median"]) is not None
            ]
        ref_gain = median(ref_candidates) if ref_candidates else float("nan")
        minus_3db_threshold = ref_gain / math.sqrt(2.0) if math.isfinite(ref_gain) else float("nan")
        half_ref_threshold = 0.5 * ref_gain if math.isfinite(ref_gain) else float("nan")

        summaries.append(
            {
                "waveform": waveform,
                "axis": axis,
                "amp_cmd_mT": amp,
                "reference_gain_median_hz_le_250": f"{ref_gain:.6g}",
                "minus_3db_gain_threshold": f"{minus_3db_threshold:.6g}",
                "half_reference_gain_threshold": f"{half_ref_threshold:.6g}",
                "f_gain_below_0p9_hz": format_optional(interpolate_first_drop(rows, 0.9)),
                "f_gain_below_0p7_hz": format_optional(interpolate_first_drop(rows, 0.7)),
                "f_gain_below_0p5_hz": format_optional(interpolate_first_drop(rows, 0.5)),
                "f_minus_3db_hz": format_optional(interpolate_first_drop(rows, minus_3db_threshold)),
                "f_half_reference_hz": format_optional(interpolate_first_drop(rows, half_ref_threshold)),
            }
        )
    return summaries


def format_optional(value: float | None) -> str:
    return "" if value is None else f"{value:.6g}"


def average_compensation_table(dynamic_rows: list[dict], max_command_mT: float = 20.0) -> list[dict]:
    groups: dict[tuple[str, str, str], list[float]] = {}
    for row in dynamic_rows:
        hz = row.get("hz_cmd", "")
        key = (row["waveform"], row["axis"], hz)
        gain = finite_float(row.get("gain_median", ""))
        freq_err = finite_float(row.get("freq_error_pct", ""))
        if gain is None or gain <= 0:
            continue
        if freq_err is not None and abs(freq_err) > 5.0:
            continue
        groups.setdefault(key, []).append(gain)

    out = []
    for (waveform, axis, hz), gains in sorted(groups.items(), key=lambda item: (item[0][0], item[0][1], float(item[0][2]))):
        avg_gain = mean(gains)
        multiplier = 1.0 / avg_gain if avg_gain > 0 else float("nan")
        row = {
            "waveform": waveform,
            "axis": axis,
            "hz": hz,
            "avg_gain_median": f"{avg_gain:.6g}",
            "command_multiplier": f"{multiplier:.6g}",
            "num_amp_trials": len(gains),
        }
        for desired in (2.0, 5.0, 8.0, 10.0, 15.0, 20.0):
            command = desired * multiplier
            row[f"command_for_{int(desired)}mT"] = f"{min(command, max_command_mT):.6g}"
            row[f"command_for_{int(desired)}mT_saturated"] = command > max_command_mT
        out.append(row)
    return out


def dynamic_amplitude_fit_table(dynamic_rows: list[dict], max_command_mT: float) -> list[dict]:
    """Fit measured magnitude = gain(f) * commanded magnitude at each frequency."""
    groups: dict[tuple[str, str, str], list[tuple[float, float, float]]] = {}
    for row in dynamic_rows:
        command = finite_float(row.get("amp_cmd_mT", ""))
        measured = finite_float(row.get("plane_mag_median_mT", ""))
        point_gain = finite_float(row.get("gain_median", ""))
        freq_err = finite_float(row.get("freq_error_pct", ""))
        if command is None or command <= 0 or measured is None or point_gain is None:
            continue
        if freq_err is not None and abs(freq_err) > 5.0:
            continue
        key = (row["waveform"], row["axis"], row["hz_cmd"])
        groups.setdefault(key, []).append((command, measured, point_gain))

    out = []
    for (waveform, axis, hz), points in sorted(
        groups.items(), key=lambda item: (item[0][0], item[0][1], float(item[0][2]))
    ):
        points.sort()
        commands = [point[0] for point in points]
        measured = [point[1] for point in points]
        point_gains = [point[2] for point in points]
        denom = sum(command * command for command in commands)
        slope = (
            sum(command * magnitude for command, magnitude in zip(commands, measured)) / denom
            if denom > 0
            else float("nan")
        )
        residuals = [
            magnitude - slope * command
            for command, magnitude in zip(commands, measured)
        ]
        sse = sum(residual * residual for residual in residuals)
        zero_total = sum(magnitude * magnitude for magnitude in measured)
        r_squared_origin = 1.0 - (sse / zero_total) if zero_total > 0 else float("nan")
        gain_cv_pct = (
            100.0 * stddev(point_gains) / mean(point_gains)
            if len(point_gains) > 1 and mean(point_gains) > 0
            else 0.0
        )
        multiplier = 1.0 / slope if slope > 0 else float("nan")
        result = {
            "waveform": waveform,
            "axis": axis,
            "hz": hz,
            "num_amp_trials": len(points),
            "command_levels_mT": ";".join(f"{value:.6g}" for value in commands),
            "gain_fit_mT_per_command_mT": f"{slope:.6g}",
            "command_multiplier": f"{multiplier:.6g}",
            "fit_rms_residual_mT": f"{math.sqrt(mean([x * x for x in residuals])):.6g}",
            "fit_max_abs_residual_mT": f"{max(abs(x) for x in residuals):.6g}",
            "gain_across_amplitudes_cv_pct": f"{gain_cv_pct:.6g}",
            "r_squared_origin_constrained": f"{r_squared_origin:.6g}",
        }
        for desired in (2.0, 4.0, 6.0, 8.0):
            command = desired * multiplier
            result[f"command_for_{int(desired)}mT"] = f"{min(command, max_command_mT):.6g}"
            result[f"command_for_{int(desired)}mT_saturated"] = command > max_command_mT
        out.append(result)
    return out


def component_frequency_fit_table(dynamic_rows: list[dict], max_command_mT: float) -> list[dict]:
    """Fit each physical field-axis component across amplitudes and rotations."""
    groups: dict[tuple[str, str, str], list[tuple[float, float, str]]] = {}
    for row in dynamic_rows:
        command = finite_float(row.get("amp_cmd_mT", ""))
        freq_err = finite_float(row.get("freq_error_pct", ""))
        if command is None or command <= 0:
            continue
        if freq_err is not None and abs(freq_err) > 5.0:
            continue
        for axis_key, amp_key in (
            ("u_component_axis", "u_amp_pk_mT"),
            ("v_component_axis", "v_amp_pk_mT"),
        ):
            measured = finite_float(row.get(amp_key, ""))
            component_axis = row.get(axis_key, "")
            if measured is None or not component_axis:
                continue
            key = (row["waveform"], component_axis, row["hz_cmd"])
            groups.setdefault(key, []).append((command, measured, row["axis"]))

    out = []
    for (waveform, component_axis, hz), points in sorted(
        groups.items(), key=lambda item: (item[0][0], item[0][1], float(item[0][2]))
    ):
        commands = [point[0] for point in points]
        measured = [point[1] for point in points]
        point_gains = [magnitude / command for command, magnitude in zip(commands, measured)]
        denom = sum(command * command for command in commands)
        slope = sum(command * magnitude for command, magnitude in zip(commands, measured)) / denom
        multiplier = 1.0 / slope if slope > 0 else float("nan")
        residuals = [
            magnitude - slope * command
            for command, magnitude in zip(commands, measured)
        ]
        rotations = sorted({point[2] for point in points})
        result = {
            "waveform": waveform,
            "component_axis": component_axis,
            "hz": hz,
            "num_points": len(points),
            "source_rotation_axes": ";".join(rotations),
            "component_gain_fit": f"{slope:.6g}",
            "command_multiplier": f"{multiplier:.6g}",
            "fit_rms_residual_mT": f"{math.sqrt(mean([x * x for x in residuals])):.6g}",
            "gain_across_points_cv_pct": (
                f"{100.0 * stddev(point_gains) / mean(point_gains):.6g}"
                if len(point_gains) > 1 and mean(point_gains) > 0 else "0"
            ),
        }
        for desired in (2.0, 4.0, 6.0, 8.0):
            command = desired * multiplier
            result[f"command_for_{int(desired)}mT"] = f"{min(command, max_command_mT):.6g}"
            result[f"command_for_{int(desired)}mT_saturated"] = command > max_command_mT
        out.append(result)
    return out


def dynamic_phase_alignment_table(dynamic_rows: list[dict]) -> list[dict]:
    """Find relative phase advances that make X/Y/Z sinusoidal outputs synchronous."""
    grouped: dict[tuple[str, str], list[tuple[str, str, float]]] = {}
    for row in dynamic_rows:
        phase_deg = finite_float(row.get("relative_phase_v_minus_u_deg", ""))
        if (
            row.get("waveform") != "sinusoid"
            or phase_deg is None
            or not row.get("u_component_axis")
            or not row.get("v_component_axis")
        ):
            continue
        key = (row["waveform"], row["hz_cmd"])
        grouped.setdefault(key, []).append(
            (
                row["u_component_axis"],
                row["v_component_axis"],
                math.radians(phase_deg),
            )
        )

    output = []
    for (waveform, hz), relations in sorted(
        grouped.items(), key=lambda item: (item[0][0], float(item[0][1]))
    ):
        averaged: dict[tuple[str, str], float] = {}
        for u_axis, v_axis, _phase in relations:
            phases = [
                phase
                for source_axis, target_axis, phase in relations
                if source_axis == u_axis and target_axis == v_axis
            ]
            averaged[(u_axis, v_axis)] = circular_mean_radians(phases) or 0.0

        # Set X as the arbitrary common-phase reference and solve for Y and Z.
        normal = [[0.0, 0.0], [0.0, 0.0]]
        rhs = [0.0, 0.0]
        equations = []
        for (u_axis, v_axis), delta in averaged.items():
            row_vec = [
                (1.0 if v_axis == "Y" else 0.0) - (1.0 if u_axis == "Y" else 0.0),
                (1.0 if v_axis == "Z" else 0.0) - (1.0 if u_axis == "Z" else 0.0),
            ]
            equations.append((row_vec, delta))
            for i in range(2):
                rhs[i] += row_vec[i] * delta
                for j in range(2):
                    normal[i][j] += row_vec[i] * row_vec[j]

        determinant = normal[0][0] * normal[1][1] - normal[0][1] * normal[1][0]
        if abs(determinant) < 1e-12:
            continue
        y_phase = (rhs[0] * normal[1][1] - rhs[1] * normal[0][1]) / determinant
        z_phase = (normal[0][0] * rhs[1] - normal[1][0] * rhs[0]) / determinant
        solved = {"X": 0.0, "Y": y_phase, "Z": z_phase}
        residuals = [
            wrap_phase_radians(solved[v_axis] - solved[u_axis] - delta)
            for (u_axis, v_axis), delta in averaged.items()
        ]
        rms_residual_deg = math.degrees(
            math.sqrt(mean([residual * residual for residual in residuals]))
        )
        output.append(
            {
                "waveform": waveform,
                "hz": hz,
                "num_phase_relationships": len(averaged),
                "x_phase_advance_deg": "0",
                "y_phase_advance_deg": f"{-math.degrees(y_phase):.6g}",
                "z_phase_advance_deg": f"{-math.degrees(z_phase):.6g}",
                "phase_fit_rms_residual_deg": f"{rms_residual_deg:.6g}",
            }
        )
    return output


def dynamic_calibration_profile_table(
    component_fits: list[dict],
    phase_rows: list[dict],
    calibration: dict[str, float],
    source_run: str,
) -> list[dict]:
    """Create the single CSV contract imported by the control GUI."""
    factor = {
        "X": max(float(calibration["xP"]), float(calibration["xM"])),
        "Y": max(float(calibration["yP"]), float(calibration["yM"])),
        "Z": float(calibration["z"]),
    }
    static_max = {axis: 10.0 / value for axis, value in factor.items()}
    phases = {
        (row["waveform"], row["hz"]): row
        for row in phase_rows
    }
    grouped: dict[tuple[str, str], dict[str, dict]] = {}
    for row in component_fits:
        if row["waveform"] != "sinusoid":
            continue
        grouped.setdefault((row["waveform"], row["hz"]), {})[row["component_axis"]] = row

    output = []
    for (waveform, hz), axis_rows in sorted(
        grouped.items(), key=lambda item: float(item[0][1])
    ):
        if not all(axis in axis_rows for axis in ("X", "Y", "Z")):
            continue
        phase = phases.get((waveform, hz), {})
        gain = {
            axis: float(axis_rows[axis]["component_gain_fit"])
            for axis in ("X", "Y", "Z")
        }
        max_output = {
            axis: static_max[axis] * gain[axis]
            for axis in ("X", "Y", "Z")
        }
        output.append(
            {
                "profile_version": "1",
                "waveform": waveform,
                "frequency_hz": hz,
                "x_gain": f"{gain['X']:.6g}",
                "x_command_multiplier": axis_rows["X"]["command_multiplier"],
                "x_phase_advance_deg": phase.get("x_phase_advance_deg", "0"),
                "x_max_output_mT": f"{max_output['X']:.6g}",
                "y_gain": f"{gain['Y']:.6g}",
                "y_command_multiplier": axis_rows["Y"]["command_multiplier"],
                "y_phase_advance_deg": phase.get("y_phase_advance_deg", "0"),
                "y_max_output_mT": f"{max_output['Y']:.6g}",
                "z_gain": f"{gain['Z']:.6g}",
                "z_command_multiplier": axis_rows["Z"]["command_multiplier"],
                "z_phase_advance_deg": phase.get("z_phase_advance_deg", "0"),
                "z_max_output_mT": f"{max_output['Z']:.6g}",
                "rotation_about_x_max_mT": f"{min(max_output['Y'], max_output['Z']):.6g}",
                "rotation_about_y_max_mT": f"{min(max_output['X'], max_output['Z']):.6g}",
                "rotation_about_z_max_mT": f"{min(max_output['X'], max_output['Y']):.6g}",
                "phase_fit_rms_residual_deg": phase.get("phase_fit_rms_residual_deg", ""),
                "static_x_max_mT": f"{static_max['X']:.6g}",
                "static_y_max_mT": f"{static_max['Y']:.6g}",
                "static_z_max_mT": f"{static_max['Z']:.6g}",
                "cal_xP_A_per_mT": f"{float(calibration['xP']):.9g}",
                "cal_xM_A_per_mT": f"{float(calibration['xM']):.9g}",
                "cal_yP_A_per_mT": f"{float(calibration['yP']):.9g}",
                "cal_yM_A_per_mT": f"{float(calibration['yM']):.9g}",
                "cal_z_A_per_mT": f"{float(calibration['z']):.9g}",
                "source_run": source_run,
            }
        )
    return output


def rotating_field_circularity_limits(dynamic_rows: list[dict]) -> list[dict]:
    groups: dict[tuple[str, str, str], list[dict]] = {}
    for row in dynamic_rows:
        key = (row["waveform"], row["axis"], row["amp_cmd_mT"])
        groups.setdefault(key, []).append(row)

    out = []
    for (waveform, axis, amp), rows in groups.items():
        sorted_rows = sorted(rows, key=lambda row: float(row["hz_cmd"]))
        result = {"waveform": waveform, "axis": axis, "amp_cmd_mT": amp}
        for threshold, name in ((0.95, "0p95"), (0.90, "0p90"), (0.80, "0p80")):
            acceptable = []
            continuous = []
            continuous_open = True
            for row in sorted_rows:
                ratio = finite_float(row.get("circularity_ratio", ""))
                hz = float(row["hz_cmd"])
                passes = ratio is not None and ratio >= threshold
                if passes:
                    acceptable.append(hz)
                    if continuous_open:
                        continuous.append(hz)
                else:
                    continuous_open = False
            result[f"max_hz_circularity_ge_{name}"] = (
                "" if not acceptable else max(acceptable)
            )
            result[f"continuous_max_hz_circularity_ge_{name}"] = (
                "" if not continuous else max(continuous)
            )
        out.append(result)
    return out


def corrected_refinement_table(dynamic_rows: list[dict]) -> list[dict]:
    """Summarize residual amplitude and circularity after an imported correction profile."""
    output = []
    for row in sorted(
        dynamic_rows, key=lambda item: (item["axis"], float(item["hz_cmd"]), float(item["amp_cmd_mT"]))
    ):
        requested = finite_float(row.get("amp_cmd_mT", ""))
        measured = finite_float(row.get("plane_mag_median_mT", ""))
        if requested is None or requested <= 0.0 or measured is None:
            continue
        output.append(
            {
                "waveform": row["waveform"],
                "axis": row["axis"],
                "requested_mT": f"{requested:.6g}",
                "hz": row["hz_cmd"],
                "measured_median_mT": f"{measured:.6g}",
                "measured_percent_of_request": f"{100.0 * measured / requested:.6g}",
                "residual_command_multiplier": f"{requested / measured:.6g}" if measured > 0 else "",
                "u_amp_pk_mT": row["u_amp_pk_mT"],
                "v_amp_pk_mT": row["v_amp_pk_mT"],
                "circularity_ratio": row["circularity_ratio"],
                "axis_leakage_rms_mT": row["axis_leakage_rms_mT"],
                "actual_freq_hz": row["actual_freq_hz"],
                "freq_error_pct": row["freq_error_pct"],
            }
        )
    return output


def configured_command_limit(run_dir: Path, requested_limit: float | None) -> float:
    if requested_limit is not None:
        if requested_limit <= 0:
            raise ValueError("--max-command-mt must be greater than zero.")
        return requested_limit

    config_path = run_dir / "run_config.json"
    if config_path.exists():
        config = json.loads(config_path.read_text())
        saved_limit = config.get("dynamic_command_limit_mT")
        if saved_limit is not None:
            return float(saved_limit)
    return 20.0


def main() -> int:
    args = parse_args()
    run_dir = Path(args.run_dir)
    manifest_path = run_dir / "trial_manifest.csv"
    if not manifest_path.exists():
        raise FileNotFoundError(f"Missing manifest: {manifest_path}")

    manifest = read_table(manifest_path)
    baseline = baseline_offset(run_dir, manifest)
    analysis_dir = run_dir / "analysis"
    analysis_dir.mkdir(exist_ok=True)

    static_rows = [
        analyze_static_trial(run_dir, row, baseline)
        for row in manifest
        if row["mode"] == "static"
    ]
    coil_trial_rows = [
        analyze_individual_coil_trial(run_dir, row, baseline)
        for row in manifest
        if row["mode"] == "coil_static"
    ]
    coil_summary, recommended_coil_factors = summarize_individual_coils(coil_trial_rows)
    dynamic_rows = [
        analyze_dynamic_trial(run_dir, row, baseline)
        for row in manifest
        if row["mode"] == "dynamic"
    ]
    recommended = recommended_static_factors(static_rows)
    limits = hardware_limits(dynamic_rows)
    bandwidth = bandwidth_summary(dynamic_rows)
    command_limit_mT = configured_command_limit(run_dir, args.max_command_mt)
    compensation = average_compensation_table(dynamic_rows, command_limit_mT)
    dynamic_fits = dynamic_amplitude_fit_table(dynamic_rows, command_limit_mT)
    component_fits = component_frequency_fit_table(dynamic_rows, command_limit_mT)
    phase_alignment = dynamic_phase_alignment_table(dynamic_rows)
    circularity = rotating_field_circularity_limits(dynamic_rows)
    run_config = json.loads((run_dir / "run_config.json").read_text()) if (run_dir / "run_config.json").exists() else {}
    source_dynamic_profile = run_config.get("dynamic_profile")
    corrected_refinement = (
        corrected_refinement_table(dynamic_rows)
        if source_dynamic_profile and dynamic_rows
        else []
    )
    profile_calibration = run_config.get("calibration")
    if not profile_calibration and manifest:
        profile_calibration = {
            "xP": float(manifest[0]["cal_xP"]),
            "xM": float(manifest[0]["cal_xM"]),
            "yP": float(manifest[0]["cal_yP"]),
            "yM": float(manifest[0]["cal_yM"]),
            "z": float(manifest[0]["cal_z"]),
        }
    dynamic_profile = (
        dynamic_calibration_profile_table(
            component_fits,
            phase_alignment,
            profile_calibration,
            str(run_dir),
        )
        if component_fits and profile_calibration and not source_dynamic_profile
        else []
    )

    if static_rows:
        write_table(
            analysis_dir / "static_summary.csv",
            static_rows,
            list(static_rows[0].keys()),
        )
    if coil_trial_rows:
        write_table(
            analysis_dir / "individual_coil_trials.csv",
            coil_trial_rows,
            list(coil_trial_rows[0].keys()),
        )
    if coil_summary:
        write_table(
            analysis_dir / "individual_coil_calibration.csv",
            coil_summary,
            list(coil_summary[0].keys()),
        )
    if dynamic_rows:
        write_table(
            analysis_dir / "dynamic_summary.csv",
            dynamic_rows,
            list(dynamic_rows[0].keys()),
        )
    if limits:
        write_table(
            analysis_dir / "hardware_limits.csv",
            limits,
            list(limits[0].keys()),
        )
    if bandwidth:
        write_table(
            analysis_dir / "bandwidth_summary.csv",
            bandwidth,
            list(bandwidth[0].keys()),
        )
    if compensation:
        write_table(
            analysis_dir / "compensation_table.csv",
            compensation,
            list(compensation[0].keys()),
        )
    if dynamic_fits:
        write_table(
            analysis_dir / "dynamic_amplitude_fit.csv",
            dynamic_fits,
            list(dynamic_fits[0].keys()),
        )
    if component_fits:
        write_table(
            analysis_dir / "component_frequency_fit.csv",
            component_fits,
            list(component_fits[0].keys()),
        )
    if phase_alignment:
        write_table(
            analysis_dir / "dynamic_phase_alignment.csv",
            phase_alignment,
            list(phase_alignment[0].keys()),
        )
    if dynamic_profile:
        write_table(
            analysis_dir / "dynamic_calibration_profile.csv",
            dynamic_profile,
            list(dynamic_profile[0].keys()),
        )
    if circularity:
        write_table(
            analysis_dir / "rotating_field_circularity_limits.csv",
            circularity,
            list(circularity[0].keys()),
        )
    if corrected_refinement:
        write_table(
            analysis_dir / "corrected_refinement_summary.csv",
            corrected_refinement,
            list(corrected_refinement[0].keys()),
        )

    (analysis_dir / "baseline_offset.json").write_text(json.dumps(baseline, indent=2))
    (analysis_dir / "recommended_static_factors.json").write_text(
        json.dumps(recommended, indent=2)
    )
    if recommended_coil_factors:
        (analysis_dir / "recommended_individual_coil_factors.json").write_text(
            json.dumps(recommended_coil_factors, indent=2)
        )

    summary_lines = [
        "Calibration Analysis Summary",
        "",
        f"Run: {run_dir}",
        f"Baseline offset: {baseline}",
        "",
        "Recommended static factors:",
    ]
    if recommended:
        for factor, values in recommended.items():
            summary_lines.append(
                f"  {factor}: current={values['current']:.6g}, "
                f"recommended_median={values['recommended_median']:.6g}, "
                f"trials={values['num_trials']}"
            )
    else:
        summary_lines.append("  No static recommendations available.")

    summary_lines.extend(["", "Individual coil calibration:"])
    if coil_summary:
        for row in coil_summary:
            summary_lines.append(
                f"  {row['coil_channel']} ({row['expected_axis']}): "
                f"gain={row['gain_mT_per_A_fit']} mT/A, "
                f"recommended_firmware_factor={row['recommended_firmware_factor']} A/mT"
            )
    else:
        summary_lines.append("  No individual-coil trials available.")

    summary_lines.extend(["", "Hardware limits:"])
    if limits:
        for row in limits:
            summary_lines.append(
                f"  {row['waveform']} axis={row['axis']} amp={row['amp_cmd_mT']} mT: "
                f"gain>=0.9 to {row['max_hz_gain_ge_0p9']} Hz, "
                f"gain>=0.7 to {row['max_hz_gain_ge_0p7']} Hz, "
                f"freq error<=5% to {row['max_hz_freq_error_le_5pct']} Hz"
            )
    else:
        summary_lines.append("  No dynamic trials available.")

    summary_lines.extend(["", "Bandwidth knee estimates:"])
    if bandwidth:
        for row in bandwidth:
            summary_lines.append(
                f"  {row['waveform']} axis={row['axis']} amp={row['amp_cmd_mT']} mT: "
                f"-3dB at {row['f_minus_3db_hz']} Hz, "
                f"gain<0.7 at {row['f_gain_below_0p7_hz']} Hz, "
                f"gain<0.5 at {row['f_gain_below_0p5_hz']} Hz"
            )
    else:
        summary_lines.append("  No bandwidth estimates available.")

    if compensation:
        summary_lines.extend([
            "",
            "Compensation table written to analysis/compensation_table.csv.",
            f"Compensation command ceiling: {command_limit_mT:.6g} mT.",
            "Rows with saturated=true require more than the configured command ceiling.",
        ])
    if dynamic_fits:
        fit_rows_with_multiple_amplitudes = [
            row for row in dynamic_fits if int(row["num_amp_trials"]) >= 2
        ]
        summary_lines.extend([
            "",
            "Dynamic amplitude fits written to analysis/dynamic_amplitude_fit.csv.",
            "Equation per frequency: measured_mT = gain_fit * commanded_mT; "
            "correction_multiplier = 1 / gain_fit.",
        ])
        if fit_rows_with_multiple_amplitudes:
            worst = max(
                fit_rows_with_multiple_amplitudes,
                key=lambda row: float(row["gain_across_amplitudes_cv_pct"]),
            )
            summary_lines.append(
                "Largest gain variability across tested magnitudes: "
                f"{worst['gain_across_amplitudes_cv_pct']}% at axis={worst['axis']}, "
                f"hz={worst['hz']}."
            )
    if circularity:
        summary_lines.extend(["", "Rotating-field circularity limits:"])
        for row in circularity:
            if row["amp_cmd_mT"] == "8":
                summary_lines.append(
                    f"  axis={row['axis']} amp=8 mT: continuous circularity>=0.90 to "
                    f"{row['continuous_max_hz_circularity_ge_0p90']} Hz; "
                    f"continuous circularity>=0.80 to "
                    f"{row['continuous_max_hz_circularity_ge_0p80']} Hz"
                )
        summary_lines.append(
            "Component-wise transfer fits written to analysis/component_frequency_fit.csv."
        )
    if dynamic_profile:
        summary_lines.extend([
            "Relative phase alignment written to analysis/dynamic_phase_alignment.csv.",
            "GUI import profile written to analysis/dynamic_calibration_profile.csv.",
        ])
    if corrected_refinement:
        summary_lines.extend([
            "",
            "Imported-profile corrected refinement:",
            "Residual corrected results written to analysis/corrected_refinement_summary.csv.",
            "No new GUI import profile is written from a compensated validation run; "
            "these residuals are intended for the next refinement model.",
        ])

    (analysis_dir / "analysis_summary.txt").write_text("\n".join(summary_lines))
    print("\n".join(summary_lines))
    print(f"\nAnalysis files written to: {analysis_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
