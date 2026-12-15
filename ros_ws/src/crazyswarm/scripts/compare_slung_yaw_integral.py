"""Run the 23 g one-cycle figure-eight yaw-integral disturbance ablation."""

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
from simulate_slung_handoff import run_simulation


CASES = (
    ("baseline", False, 0.0),
    ("bias_no_integral", False, 0.0015),
    ("bias_yaw_integral", True, 0.0015),
    ("bias4_no_integral", False, 0.0040),
    ("bias4_yaw_integral", True, 0.0040),
    ("bias4_yaw_integral_fast", True, 0.0040),
)


def run_case(output, name, enabled, bias_n):
    overrides = {"slung_payload": {
        "transport_yaw_integral": {
            "enabled": enabled,
            "gain_nm_per_rad_s": 1.e-3 if name.endswith("_fast") else 5.e-4,
            "limit_nm": 1.2e-3, "rate_limit_nmps": 1.5e-4},
        "null_space_mode": "potential_ch7",
        "independent_potential_avoidance": {"enabled": False},
    }}
    directory = output / name
    result = run_simulation(directory, overrides, time_limit_s=150.,
                            start_from_ground=True, yaw_bias_force_n=bias_n)
    summary = dict(name=name, integral_enabled=enabled,
                   yaw_bias_per_vehicle_n=bias_n, **result)
    (directory / "summary.json").write_text(json.dumps(summary, indent=2)+"\n")
    return summary


def summarize(output, case):
    name, enabled, bias_n = case
    directory = output / name
    summary = json.loads((directory / "summary.json").read_text())
    data = []
    with (directory / "simulation_trace.csv").open() as source:
        for row in csv.DictReader(source):
            if row["vehicle_id"] != "3":
                continue
            try:
                error = math.degrees(math.atan2(
                    math.sin(float(row["payload_yaw_rad"])
                             - float(row["payload_target_yaw_rad"])),
                    math.cos(float(row["payload_yaw_rad"])
                             - float(row["payload_target_yaw_rad"]))))
                roll = math.degrees(float(row["payload_roll_rad"]))
                pitch = math.degrees(float(row["payload_pitch_rad"]))
                tm = float(row["control_time_s"])
                handoff = float(row["handoff_elapsed_s"])
            except (ValueError, KeyError):
                continue
            data.append((tm, handoff, error, roll, pitch,
                         row["payload_trajectory_phase"],
                         float(row.get("payload_yaw_integral_moment_nm", "nan"))))
    array = [r for r in data if r[5] == "figure_eight"]
    def rms(index, rows):
        return float(np.sqrt(np.mean([r[index]**2 for r in rows]))) if rows else None
    bias_rows = [r for r in data if 8. <= r[1] < 60.]
    settle = None
    if bias_n > 0.:
        first_excursion = next((row[0] for row in bias_rows
                                if row[1] >= 8. and abs(row[2]) > 3.), None)
        if first_excursion is not None:
            for row in bias_rows:
                if row[0] < first_excursion:
                    continue
                window = [x for x in bias_rows if row[0] <= x[0] < row[0] + 1.]
                if (window and window[-1][0] >= row[0] + .9
                        and all(abs(x[2]) <= 3. for x in window)):
                    settle = row[1] - 8.
                    break
    return dict(
        case=name, yaw_integral_enabled=enabled, yaw_bias_each_vehicle_n=bias_n,
        success=summary["success"], failure=summary["failure"],
        safety_reason=summary["payload_safety_reason"],
        reference_completed=summary["payload_circle_reference_completion_observed"],
        landed=summary["validation_completed"],
        handoff_time_s=summary["handoff_time_s"],
        yaw_bias_settle_s=settle,
        gain_nm_per_rad_s=(1.e-3 if name.endswith("_fast") else 5.e-4),
        figure_eight_yaw_rmse_deg=rms(2, array),
        figure_eight_yaw_peak_abs_deg=max((abs(r[2]) for r in array), default=None),
        figure_eight_roll_rmse_deg=rms(3, array),
        figure_eight_pitch_rmse_deg=rms(4, array),
        max_abs_yaw_integral_nm=max((abs(r[6]) for r in data if math.isfinite(r[6])),
                                    default=0.),
        figure_eight_samples=len(array))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--reuse", action="store_true")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    results = []
    for name, enabled, bias_n in CASES:
        summary_path = args.output/name/"summary.json"
        if not args.reuse or not summary_path.exists():
            run_case(args.output, name, enabled, bias_n)
        results.append(summarize(args.output, (name, enabled, bias_n)))
        print(results[-1], flush=True)
    with (args.output/"yaw_integral_comparison.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(results[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(results)


if __name__ == "__main__":
    main()
