"""
Run calibration and frequency-response trials for the Teensy magnetic actuator.

This script uses the existing MagneticControllerLib serial backend. It records
one CSV per trial and writes a manifest so analysis can be repeated later.

Example:
    python calibration_tools/calibration_sequence.py --port COM8 --profile smoke
    python calibration_tools/calibration_sequence.py --port COM8 --profile full
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import time
from datetime import datetime
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from GUI_Helper_DualSense_Lib import DEFAULT_CALIBRATION


AXES = {
    "+X": (1.0, 0.0, 0.0),
    "-X": (-1.0, 0.0, 0.0),
    "+Y": (0.0, 1.0, 0.0),
    "-Y": (0.0, -1.0, 0.0),
    "+Z": (0.0, 0.0, 1.0),
    "-Z": (0.0, 0.0, -1.0),
}

ROTATION_AXES = {
    "X": (1.0, 0.0, 0.0),
    "Y": (0.0, 1.0, 0.0),
    "Z": (0.0, 0.0, 1.0),
    "XY45": (1.0 / math.sqrt(2.0), 1.0 / math.sqrt(2.0), 0.0),
    "XZ45": (1.0 / math.sqrt(2.0), 0.0, 1.0 / math.sqrt(2.0)),
    "YZ45": (0.0, 1.0 / math.sqrt(2.0), 1.0 / math.sqrt(2.0)),
    "XYZ": (1.0 / math.sqrt(3.0), 1.0 / math.sqrt(3.0), 1.0 / math.sqrt(3.0)),
}

INDIVIDUAL_COILS = {
    "xp": {"expected_axis": "+X"},
    "xm": {"expected_axis": "-X"},
    "yp": {"expected_axis": "+Y"},
    "ym": {"expected_axis": "-Y"},
    "z": {"expected_axis": "+Z"},
}

WIDEBAND_AMPLITUDES_MT = [2.0, 4.0, 6.0, 8.0]
WIDEBAND_COMMAND_LIMIT_MT = 8.0
WIDEBAND_FREQUENCIES_HZ = [
    1.0,
    2.0,
    5.0,
    10.0,
    20.0,
    30.0,
    40.0,
    50.0,
    60.0,
    75.0,
    100.0,
    125.0,
    150.0,
    175.0,
    200.0,
    225.0,
    250.0,
    265.0,
    275.0,
    285.0,
    295.0,
    305.0,
    315.0,
    325.0,
    335.0,
    350.0,
    375.0,
    400.0,
    425.0,
    450.0,
    475.0,
    500.0,
]
REFINEMENT_FREQUENCIES_HZ = [
    200.0,
    250.0,
    275.0,
    300.0,
    325.0,
    350.0,
    375.0,
    400.0,
    425.0,
    450.0,
    475.0,
    500.0,
]
REFINEMENT_STANDARD_AMPLITUDES_MT = [2.0, 4.0, 6.0, 8.0]
REFINEMENT_DEFAULT_AXES = ["X", "Y", "Z", "XY45"]

MANIFEST_FIELDS = [
    "trial_id",
    "timestamp",
    "file",
    "mode",
    "waveform",
    "axis_label",
    "axis_x",
    "axis_y",
    "axis_z",
    "amp_mT",
    "hz",
    "coil_channel",
    "current_A",
    "settle_s",
    "record_s",
    "cal_xP",
    "cal_xM",
    "cal_yP",
    "cal_yM",
    "cal_z",
    "notes",
]


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Run magnetic actuator calibration trials and save CSV data."
    )
    parser.add_argument("--port", help="Teensy COM port, for example COM8.")
    parser.add_argument(
        "--out",
        default=str(Path(__file__).resolve().parent / "calibration_runs"),
        help="Output folder for timestamped run directories.",
    )
    parser.add_argument(
        "--profile",
        choices=[
            "smoke",
            "coil-static",
            "static",
            "dynamic",
            "bandwidth",
            "wideband",
            "refine",
            "full",
        ],
        default="smoke",
        help="Trial set to run. Start with smoke before full.",
    )
    parser.add_argument(
        "--waveforms",
        default=None,
        help="Comma-separated dynamic waveforms: sinusoid,square. Defaults depend on profile.",
    )
    parser.add_argument(
        "--coil-currents",
        default="1,2,3,4,5,6,7,8,9,10",
        help="Positive direct-current magnitudes in A for coil-static; both signs are tested.",
    )
    parser.add_argument(
        "--coil-cooldown-s",
        type=float,
        default=1.0,
        help="Zero-current cooldown after each individual-coil trial in seconds.",
    )
    parser.add_argument(
        "--max-freq",
        type=float,
        default=500.0,
        help="Maximum dynamic-test frequency in Hz.",
    )
    parser.add_argument("--baseline-s", type=float, default=3.0)
    parser.add_argument("--static-settle-s", type=float, default=0.7)
    parser.add_argument("--static-record-s", type=float, default=1.5)
    parser.add_argument("--dynamic-settle-s", type=float, default=0.5)
    parser.add_argument("--dynamic-record-s", type=float, default=2.0)
    parser.add_argument(
        "--dynamic-cooldown-s",
        type=float,
        default=None,
        help="Zero-field recovery after each dynamic trial. Wideband/refine default to 0.25 s.",
    )
    parser.add_argument(
        "--dynamic-profile",
        default=None,
        help="GUI-import dynamic_calibration_profile.csv to apply while running sinusoidal trials.",
    )
    parser.add_argument(
        "--refine-axes",
        default=",".join(REFINEMENT_DEFAULT_AXES),
        help=(
            "Comma-separated rotation axes for --profile refine. "
            "Choices: X,Y,Z,XY45,XZ45,YZ45,XYZ."
        ),
    )
    parser.add_argument(
        "--refine-headroom",
        type=float,
        default=0.90,
        help=(
            "Fraction of the imported profile's predicted maximum used as the "
            "highest refinement test command. Default: 0.90."
        ),
    )
    parser.add_argument(
        "--refine-cap-mt",
        type=float,
        default=8.0,
        help="Maximum requested magnitude tested by --profile refine. Default: 8 mT.",
    )
    return parser.parse_args()


def current_calibration() -> dict[str, float]:
    return {key: float(value) for key, value in DEFAULT_CALIBRATION.items()}


def choose_port(controller: MagneticControllerLib, requested_port: str | None) -> str:
    if requested_port:
        return requested_port

    ports = [p for p in controller.get_ports() if p != "No Ports"]
    if len(ports) == 1:
        return ports[0]

    if not ports:
        raise RuntimeError("No serial ports found. Pass --port COMx after connecting the Teensy.")

    raise RuntimeError(
        "Multiple serial ports found. Pass --port explicitly. Ports: " + ", ".join(ports)
    )


def make_run_dir(out_root: Path) -> Path:
    run_name = datetime.now().strftime("calibration_%Y%m%d_%H%M%S")
    run_dir = out_root / run_name
    (run_dir / "trial_csvs").mkdir(parents=True, exist_ok=False)
    return run_dir


def write_manifest_header(path: Path) -> None:
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=MANIFEST_FIELDS)
        writer.writeheader()


def append_manifest(path: Path, row: dict) -> None:
    with path.open("a", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=MANIFEST_FIELDS)
        writer.writerow(row)


def build_manifest_row(
    *,
    trial_id: str,
    rel_file: str,
    mode: str,
    waveform: str,
    axis_label: str,
    axis: tuple[float, float, float],
    amp_mT: float,
    hz: float,
    coil_channel: str = "",
    current_a: float | str = "",
    settle_s: float,
    record_s: float,
    calibration: dict[str, float],
    notes: str = "",
) -> dict:
    return {
        "trial_id": trial_id,
        "timestamp": datetime.now().isoformat(timespec="seconds"),
        "file": rel_file,
        "mode": mode,
        "waveform": waveform,
        "axis_label": axis_label,
        "axis_x": axis[0],
        "axis_y": axis[1],
        "axis_z": axis[2],
        "amp_mT": amp_mT,
        "hz": hz,
        "coil_channel": coil_channel,
        "current_A": current_a,
        "settle_s": settle_s,
        "record_s": record_s,
        "cal_xP": calibration["xP"],
        "cal_xM": calibration["xM"],
        "cal_yP": calibration["yP"],
        "cal_yM": calibration["yM"],
        "cal_z": calibration["z"],
        "notes": notes,
    }


def run_logged_trial(
    *,
    controller: MagneticControllerLib,
    run_dir: Path,
    manifest_path: Path,
    trial_id: str,
    mode: str,
    waveform: str,
    axis_label: str,
    axis: tuple[float, float, float],
    amp_mT: float,
    hz: float,
    coil_channel: str = "",
    current_a: float | str = "",
    settle_s: float,
    record_s: float,
    calibration: dict[str, float],
    command,
    notes: str = "",
) -> None:
    csv_name = f"{trial_id}.csv"
    csv_path = run_dir / "trial_csvs" / csv_name
    rel_file = str(Path("trial_csvs") / csv_name)

    if mode == "coil_static":
        print(f"[{trial_id}] single coil={coil_channel} current={float(current_a):g} A")
    else:
        print(f"[{trial_id}] {mode} {waveform} axis={axis_label} amp={amp_mT:g} mT hz={hz:g}")

    controller.stop()
    time.sleep(0.15)
    command()
    if settle_s > 0:
        time.sleep(settle_s)

    controller.start_csv_log(str(csv_path))
    time.sleep(record_s)
    controller.stop_csv_log()
    controller.stop()
    time.sleep(0.15)

    append_manifest(
        manifest_path,
        build_manifest_row(
            trial_id=trial_id,
            rel_file=rel_file,
            mode=mode,
            waveform=waveform,
            axis_label=axis_label,
            axis=axis,
            amp_mT=amp_mT,
            hz=hz,
            coil_channel=coil_channel,
            current_a=current_a,
            settle_s=settle_s,
            record_s=record_s,
            calibration=calibration,
            notes=notes,
        ),
    )


def profile_static_axes(profile: str) -> list[str]:
    if profile == "smoke":
        return ["+X", "-X", "+Y", "-Y", "+Z"]
    return ["+X", "-X", "+Y", "-Y", "+Z", "-Z"]


def parse_positive_currents(value: str) -> list[float]:
    currents = []
    for token in value.split(","):
        amps = float(token.strip())
        if amps <= 0.0 or amps > 10.0:
            raise ValueError("Coil-static current magnitudes must be greater than 0 and <= 10 A.")
        currents.append(amps)
    if not currents:
        raise ValueError("Provide at least one coil-static current magnitude.")
    return currents


def profile_static_amps(profile: str) -> list[float]:
    if profile == "smoke":
        return [5.0, 10.0]
    return [2.0, 5.0, 10.0, 15.0, 20.0]


def profile_dynamic_axes(profile: str, refine_axes_arg: str | None = None) -> list[str]:
    if profile == "refine":
        labels = [
            item.strip().upper()
            for item in (refine_axes_arg or "").split(",")
            if item.strip()
        ]
        if not labels:
            raise ValueError("Provide at least one --refine-axes value.")
        unknown = [label for label in labels if label not in ROTATION_AXES]
        if unknown:
            raise ValueError(
                "Unknown refinement axis/axes: "
                + ", ".join(unknown)
                + ". Use X,Y,Z,XY45,XZ45,YZ45,XYZ."
            )
        return labels
    if profile in ("smoke", "bandwidth"):
        return ["Z"]
    return ["X", "Y", "Z"]


def profile_dynamic_amps(profile: str) -> list[float]:
    if profile == "wideband":
        return WIDEBAND_AMPLITUDES_MT
    if profile in ("smoke", "bandwidth"):
        return [5.0, 10.0]
    return [5.0, 10.0]


def profile_dynamic_freqs(profile: str, max_freq: float) -> list[float]:
    if profile == "smoke":
        freqs = [50.0, 100.0, 250.0, 400.0, 500.0]
    elif profile == "wideband":
        freqs = WIDEBAND_FREQUENCIES_HZ
    elif profile == "bandwidth":
        freqs = [
            50.0,
            75.0,
            100.0,
            125.0,
            150.0,
            175.0,
            200.0,
            225.0,
            250.0,
            275.0,
            300.0,
            325.0,
            350.0,
            375.0,
            400.0,
            425.0,
            450.0,
            475.0,
            500.0,
        ]
    elif profile == "refine":
        freqs = REFINEMENT_FREQUENCIES_HZ
    else:
        freqs = [
            1.0,
            5.0,
            10.0,
            25.0,
            50.0,
            75.0,
            100.0,
            150.0,
            200.0,
            250.0,
            300.0,
            350.0,
            400.0,
            450.0,
            500.0,
        ]
    return [f for f in freqs if f <= max_freq]


def profile_waveforms(profile: str, waveforms_arg: str | None) -> list[tuple[str, str]]:
    if waveforms_arg:
        names = [item.strip().lower() for item in waveforms_arg.split(",") if item.strip()]
    elif profile in ("wideband", "refine"):
        names = ["sinusoid"]
    elif profile == "bandwidth":
        names = ["sinusoid", "square"]
    else:
        names = ["sinusoid", "square"]

    output = []
    for name in names:
        if name in ("sin", "sine", "sinusoid", "f2"):
            output.append(("sinusoid", "f2"))
        elif name in ("square", "alternating", "alt", "f3"):
            output.append(("square", "f3"))
        else:
            raise ValueError(f"Unknown waveform '{name}'. Use sinusoid,square.")
    return output


def dynamic_record_seconds(profile: str, hz: float, minimum_s: float) -> float:
    if profile == "wideband":
        return max(minimum_s, 5.0 / hz)
    return minimum_s


def dynamic_settle_seconds(profile: str, hz: float, minimum_s: float) -> float:
    if profile == "wideband":
        return max(minimum_s, 1.0 / hz)
    return minimum_s


def dynamic_cooldown_seconds(profile: str, requested_s: float | None) -> float:
    if requested_s is not None:
        return requested_s
    return 0.25 if profile in ("wideband", "refine") else 0.0


def predicted_sinusoidal_max(
    dynamic_profile, hz: float, axis: tuple[float, float, float]
) -> float:
    """Compute the imported profile's corrected limit for any rotation axis."""
    from GUI_Helper_DualSense_Lib import VectorMath

    correction = dynamic_profile.interpolate(hz)
    u, v = VectorMath.rotation_basis(axis)
    demand = [
        math.sqrt(u[index] ** 2 + v[index] ** 2)
        for index in range(3)
    ]
    limits = [
        correction["x_max_output_mT"],
        correction["y_max_output_mT"],
        correction["z_max_output_mT"],
    ]
    return min(
        limit / component
        for limit, component in zip(limits, demand)
        if component > 1e-9
    )


def refinement_amplitudes(
    dynamic_profile,
    hz: float,
    axis: tuple[float, float, float],
    headroom: float,
    cap_mt: float,
) -> tuple[list[float], float]:
    """Choose standard and near-limit commands without trusting the limit fully."""
    predicted_max = predicted_sinusoidal_max(dynamic_profile, hz, axis)
    safe_ceiling = min(cap_mt, headroom * predicted_max)
    candidates = [
        amp for amp in REFINEMENT_STANDARD_AMPLITUDES_MT if amp <= safe_ceiling + 1e-9
    ]
    candidates.extend(
        value for value in (0.5 * safe_ceiling, 0.75 * safe_ceiling, safe_ceiling)
        if value >= 1.0
    )

    amplitudes: list[float] = []
    for value in sorted(candidates):
        rounded = round(value, 3)
        if not amplitudes or abs(rounded - amplitudes[-1]) >= 0.20:
            amplitudes.append(rounded)
        elif rounded > amplitudes[-1]:
            amplitudes[-1] = rounded
    return amplitudes, predicted_max


def save_run_config(run_dir: Path, args: argparse.Namespace, calibration: dict[str, float]) -> None:
    config = {
        "created": datetime.now().isoformat(timespec="seconds"),
        "profile": args.profile,
        "max_freq": args.max_freq,
        "baseline_s": args.baseline_s,
        "static_settle_s": args.static_settle_s,
        "static_record_s": args.static_record_s,
        "dynamic_settle_s": args.dynamic_settle_s,
        "dynamic_record_s": args.dynamic_record_s,
        "dynamic_cooldown_s": dynamic_cooldown_seconds(args.profile, args.dynamic_cooldown_s),
        "dynamic_profile": args.dynamic_profile,
        "dynamic_command_limit_mT": (
            WIDEBAND_COMMAND_LIMIT_MT if args.profile == "wideband" else None
        ),
        "refine_axes": (
            profile_dynamic_axes(args.profile, args.refine_axes)
            if args.profile == "refine" else None
        ),
        "refine_frequencies_Hz": (
            profile_dynamic_freqs(args.profile, args.max_freq)
            if args.profile == "refine" else None
        ),
        "refine_headroom": args.refine_headroom if args.profile == "refine" else None,
        "refine_cap_mT": args.refine_cap_mt if args.profile == "refine" else None,
        "coil_currents_A": parse_positive_currents(args.coil_currents),
        "coil_cooldown_s": args.coil_cooldown_s,
        "calibration": calibration,
    }
    (run_dir / "run_config.json").write_text(json.dumps(config, indent=2))


def main() -> int:
    args = parse_args()
    if args.coil_cooldown_s < 0.0:
        raise ValueError("--coil-cooldown-s must be greater than or equal to zero.")
    if args.dynamic_cooldown_s is not None and args.dynamic_cooldown_s < 0.0:
        raise ValueError("--dynamic-cooldown-s must be greater than or equal to zero.")
    if args.profile == "refine" and not args.dynamic_profile:
        raise ValueError("--profile refine requires --dynamic-profile with the profile being validated.")
    if not 0.0 < args.refine_headroom <= 1.0:
        raise ValueError("--refine-headroom must be greater than 0 and no more than 1.")
    if args.refine_cap_mt <= 0.0:
        raise ValueError("--refine-cap-mt must be greater than zero.")
    from GUI_Helper_Teensy_Lib import MagneticControllerLib

    calibration = current_calibration()
    run_dir = make_run_dir(Path(args.out))
    manifest_path = run_dir / "trial_manifest.csv"
    write_manifest_header(manifest_path)
    save_run_config(run_dir, args, calibration)

    controller = MagneticControllerLib()
    port = choose_port(controller, args.port)

    print(f"Output: {run_dir}")
    print(f"Connecting to {port}...")

    if not controller.connect(port):
        raise RuntimeError(f"Could not connect to {port}.")

    dynamic_profile = None
    try:
        controller.set_calibration(
            calibration["xP"],
            calibration["xM"],
            calibration["yP"],
            calibration["yM"],
            calibration["z"],
        )
        if args.dynamic_profile:
            dynamic_profile = controller.load_dynamic_calibration_profile(args.dynamic_profile)
            if not dynamic_profile.matches_static_calibration(calibration):
                raise ValueError(
                    "Dynamic profile static calibration factors do not match the sequence calibration."
                )
            print(
                "Dynamic sinusoidal compensation loaded: "
                f"{args.dynamic_profile} ({dynamic_profile.min_frequency_hz:g}-"
                f"{dynamic_profile.max_frequency_hz:g} Hz)"
            )
        controller.drivers_on()
        time.sleep(0.25)

        baseline_id = "000_baseline"
        baseline_csv = run_dir / "trial_csvs" / f"{baseline_id}.csv"
        print(f"[{baseline_id}] baseline drivers on, field stopped")
        controller.stop()
        time.sleep(0.5)
        controller.start_csv_log(str(baseline_csv))
        time.sleep(args.baseline_s)
        controller.stop_csv_log()
        append_manifest(
            manifest_path,
            build_manifest_row(
                trial_id=baseline_id,
                rel_file=str(Path("trial_csvs") / f"{baseline_id}.csv"),
                mode="baseline",
                waveform="stop",
                axis_label="none",
                axis=(0.0, 0.0, 0.0),
                amp_mT=0.0,
                hz=0.0,
                settle_s=0.5,
                record_s=args.baseline_s,
                calibration=calibration,
                notes="Drivers enabled; DACs at neutral.",
            ),
        )

        trial_num = 1

        if args.profile in ("coil-static", "full"):
            currents = parse_positive_currents(args.coil_currents)
            coil_trials = len(INDIVIDUAL_COILS) * len(currents) * 2
            print(
                f"Individual-coil sweep: {coil_trials} trials through "
                f"+/-{max(currents):g} A with {args.coil_cooldown_s:g} s cooldown."
            )
            for channel, coil_info in INDIVIDUAL_COILS.items():
                axis_label = coil_info["expected_axis"]
                axis = AXES[axis_label]
                for current_magnitude in currents:
                    for current_a in (current_magnitude, -current_magnitude):
                        direction = "p" if current_a > 0 else "m"
                        trial_id = (
                            f"{trial_num:03d}_coil_{channel}_{direction}{current_magnitude:g}A"
                        )
                        run_logged_trial(
                            controller=controller,
                            run_dir=run_dir,
                            manifest_path=manifest_path,
                            trial_id=trial_id,
                            mode="coil_static",
                            waveform="direct_current",
                            axis_label=axis_label,
                            axis=axis,
                            amp_mT=0.0,
                            hz=0.0,
                            coil_channel=channel,
                            current_a=current_a,
                            settle_s=args.static_settle_s,
                            record_s=args.static_record_s,
                            calibration=calibration,
                            command=lambda channel=channel, current_a=current_a: controller.single_coil_amps(
                                channel, current_a
                            ),
                            notes="One physical coil driven directly in amperes; other DAC channels neutral.",
                        )
                        if args.coil_cooldown_s > 0.0:
                            time.sleep(args.coil_cooldown_s)
                        trial_num += 1

        if args.profile in ("smoke", "static", "full"):
            for axis_label in profile_static_axes(args.profile):
                axis = AXES[axis_label]
                for amp in profile_static_amps(args.profile):
                    trial_id = f"{trial_num:03d}_static_{axis_label.replace('+', 'p').replace('-', 'm')}_{amp:g}mT"
                    run_logged_trial(
                        controller=controller,
                        run_dir=run_dir,
                        manifest_path=manifest_path,
                        trial_id=trial_id,
                        mode="static",
                        waveform="f1",
                        axis_label=axis_label,
                        axis=axis,
                        amp_mT=amp,
                        hz=0.0,
                        settle_s=args.static_settle_s,
                        record_s=args.static_record_s,
                        calibration=calibration,
                        command=lambda a=axis, amp=amp: controller.f1(a[0], a[1], a[2], amp),
                    )
                    trial_num += 1

        if args.profile in ("smoke", "dynamic", "bandwidth", "wideband", "refine", "full"):
            cooldown_s = dynamic_cooldown_seconds(args.profile, args.dynamic_cooldown_s)
            axis_labels = profile_dynamic_axes(args.profile, args.refine_axes)
            if args.profile == "wideband":
                freqs = profile_dynamic_freqs(args.profile, args.max_freq)
                num_trials = (
                    len(profile_waveforms(args.profile, args.waveforms))
                    * len(axis_labels)
                    * len(profile_dynamic_amps(args.profile))
                    * len(freqs)
                )
                seconds = 0.0
                for _waveform, _command in profile_waveforms(args.profile, args.waveforms):
                    for _axis in axis_labels:
                        for _amp in profile_dynamic_amps(args.profile):
                            for hz in freqs:
                                seconds += (
                                    0.30
                                    + dynamic_settle_seconds(
                                        args.profile, hz, args.dynamic_settle_s
                                    )
                                    + dynamic_record_seconds(args.profile, hz, args.dynamic_record_s)
                                    + cooldown_s
                                )
                print(
                    f"Wideband sinusoidal sweep: {num_trials} trials, axes X/Y/Z, "
                    f"amplitudes={profile_dynamic_amps(args.profile)} mT, "
                    f"frequencies={min(freqs):g}-{max(freqs):g} Hz. "
                    f"Estimated dynamic time={seconds / 60.0:.1f} min."
                )
            elif args.profile == "refine":
                freqs = profile_dynamic_freqs(args.profile, args.max_freq)
                planned: list[tuple[str, tuple[float, float, float], float, float, float]] = []
                for axis_label in axis_labels:
                    axis = ROTATION_AXES[axis_label]
                    for hz in freqs:
                        amplitudes, predicted_max = refinement_amplitudes(
                            dynamic_profile,
                            hz,
                            axis,
                            args.refine_headroom,
                            args.refine_cap_mt,
                        )
                        planned.extend(
                            (axis_label, axis, amp, hz, predicted_max)
                            for amp in amplitudes
                        )
                seconds = sum(
                    0.30
                    + dynamic_settle_seconds(args.profile, hz, args.dynamic_settle_s)
                    + dynamic_record_seconds(args.profile, hz, args.dynamic_record_s)
                    + cooldown_s
                    for _axis_label, _axis, _amp, hz, _predicted_max in planned
                )
                print(
                    f"Corrected refinement sweep: {len(planned)} trials, axes={axis_labels}, "
                    f"frequencies={min(freqs):g}-{max(freqs):g} Hz, "
                    f"target ceiling=min({args.refine_cap_mt:g} mT, "
                    f"{100.0 * args.refine_headroom:.0f}% of predicted max). "
                    f"Estimated dynamic time={seconds / 60.0:.1f} min."
                )
            for waveform, command_name in profile_waveforms(args.profile, args.waveforms):
                for axis_label in axis_labels:
                    axis = ROTATION_AXES[axis_label]
                    trial_points: list[tuple[float, float, float | None]] = []
                    if args.profile == "refine":
                        for hz in profile_dynamic_freqs(args.profile, args.max_freq):
                            amplitudes, predicted_max = refinement_amplitudes(
                                dynamic_profile,
                                hz,
                                axis,
                                args.refine_headroom,
                                args.refine_cap_mt,
                            )
                            trial_points.extend(
                                (amp, hz, predicted_max) for amp in amplitudes
                            )
                    else:
                        trial_points = [
                            (amp, hz, None)
                            for amp in profile_dynamic_amps(args.profile)
                            for hz in profile_dynamic_freqs(args.profile, args.max_freq)
                        ]
                    for amp, hz, predicted_max in trial_points:
                        trial_id = (
                            f"{trial_num:03d}_{waveform}_axis{axis_label}_"
                            f"{amp:g}mT_{hz:g}Hz"
                        )
                        if dynamic_profile is not None and waveform == "sinusoid":
                            safe_max = predicted_sinusoidal_max(dynamic_profile, hz, axis)
                            if amp > safe_max + 1e-9:
                                print(
                                    f"[skip] {trial_id}: {amp:g} mT exceeds "
                                    f"corrected max {safe_max:.3f} mT."
                                )
                                trial_num += 1
                                continue
                        if command_name == "f2":
                            command = lambda a=axis, amp=amp, hz=hz: controller.f2(
                                a[0], a[1], a[2], amp, hz
                            )
                        else:
                            command = lambda a=axis, amp=amp, hz=hz: controller.f3(
                                a[0], a[1], a[2], amp, hz
                            )
                        record_s = dynamic_record_seconds(
                            args.profile, hz, args.dynamic_record_s
                        )
                        settle_s = dynamic_settle_seconds(
                            args.profile, hz, args.dynamic_settle_s
                        )
                        run_logged_trial(
                            controller=controller,
                            run_dir=run_dir,
                            manifest_path=manifest_path,
                            trial_id=trial_id,
                            mode="dynamic",
                            waveform=waveform,
                            axis_label=axis_label,
                            axis=axis,
                            amp_mT=amp,
                            hz=hz,
                            settle_s=settle_s,
                            record_s=record_s,
                            calibration=calibration,
                            command=command,
                            notes=(
                                (
                                    "Corrected refinement trial. Imported-profile predicted "
                                    f"maximum={predicted_max:.6g} mT; requested command is "
                                    "selected below that envelope."
                                    if args.profile == "refine"
                                    else "Sinusoidal wide-band rotating field within uniform "
                                    "8 mT Z-limited envelope."
                                )
                                + (
                                    " Dynamic calibration compensation active."
                                    if args.dynamic_profile and waveform == "sinusoid"
                                    else ""
                                )
                                if args.profile in ("wideband", "refine")
                                else "Dynamic rotating/square field as implemented by f2/f3."
                            ),
                        )
                        if cooldown_s > 0.0:
                            time.sleep(cooldown_s)
                        trial_num += 1

        print("Calibration run complete.")
        print(f"Manifest: {manifest_path}")
        print("Next: run analyze_calibration.py on this run directory.")
        return 0

    finally:
        try:
            controller.stop()
        except Exception:
            pass
        try:
            controller.drivers_off()
        except Exception:
            pass
        controller.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
