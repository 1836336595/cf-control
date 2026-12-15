"""Reproduce the ground-to-touchdown static and potential comparison offline."""

import argparse
import csv
import json
from multiprocessing import get_context
from pathlib import Path

import numpy as np

from simulate_slung_handoff import run_simulation

MODES = ("static_radial", "potential_ch7")
CASES = ("hover", "figure_eight", "circular_lobes", "squeeze", "squeeze_light")


def replay(job):
    directory, case, mode = job
    trajectory = {"mode": "hover" if case in ("hover", "squeeze", "squeeze_light") else "figure_eight"}
    if case == "circular_lobes":
        trajectory.update(figure_eight_style=case, revolutions=2.)
    overrides = {
        "slung_payload": dict(trajectory=trajectory, transport_force_mode="pos_fast",
                              null_space_mode=mode, independent_potential_avoidance={
                                  "enabled": mode != "static_radial"}),
        "slung_simulation": dict(initial_vehicle_positions_m=[
            [.45, 0., .02], [-.36, .38, .02], [-.36, -.38, .02]]),
    }
    result = run_simulation(directory, overrides, time_limit_s=300., start_from_ground=True,
                            squeeze_force_n={"squeeze": .05, "squeeze_light": .015}.get(case, 0.))
    print(case, mode, result["final_time_s"], result["phases"],
          result["terminal_reason"], flush=True)


def data(directory, case, mode):
    summary = json.loads((directory / "summary.json").read_text())
    keys = ["handoff_elapsed_s", "desired_tension_n", "null_space_applied_rms_n",
            "null_space_wrench_residual_inf", "thrust_fraction", "payload_attitude_error_deg"]
    keys += [prefix + axis for prefix in ("position_", "payload_position_",
                                          "payload_target_position_") for axis in "xyz"]
    with (directory / "simulation_trace.csv").open() as stream:
        rows = csv.reader(stream)
        header = next(rows)
        columns = [header.index(k) for k in keys]
        phase = header.index("payload_trajectory_phase")
        ident = header.index("vehicle_id")
        samples = []
        for row in rows:
            samples.append([float(row[j]) for j in columns]
                           + [int(row[ident]), row[phase] == "figure_eight"])
    values = np.asarray(samples).reshape(-1, 3, len(keys)+2)
    if not np.all(values[:, :, -2] == [3, 4, 5]):
        raise ValueError("comparison expects ordered cf3, cf4, cf5 traces")
    t, _, rms, residual, _, angle = values[:, 0, :6].T
    xyz = values[:, :, 6:9]
    d12, d13, d23 = (np.linalg.norm(xyz[:, a]-xyz[:, b], axis=1)
                     for a, b in ((0, 1), (0, 2), (1, 2)))
    position = values[:, 0, 9:12]
    reference = values[:, 0, 12:15]
    error = np.linalg.norm(position-reference, axis=1)
    tracking = ((values[:, 0, -1] == 1) if case in ("figure_eight", "circular_lobes")
                else (t >= 17.) & (t < 40.))
    # Never include release or independent descent in the tracking metrics.
    end = summary["observed_transport_before_landing_s"]
    if end is not None:
        tracking &= t < end
    window = (t >= 22.) & (t < 27.) if case.startswith("squeeze") else tracking

    def metric(function, samples):
        return float(function(samples)) if len(samples) else None

    def rmse(samples):
        return np.sqrt(np.mean(samples**2))

    metrics = dict(
        case=case, mode=mode, samples=int(tracking.sum()),
        position_rmse_m=metric(rmse, error[tracking]),
        attitude_rmse_deg=metric(rmse, angle[tracking]),
        min_dist_m=float(np.min([d12, d13, d23])),
        min_d23_m=metric(np.min, d23[window]),
        min_tension_n=metric(np.min, values[tracking, :, 1]),
        max_tension_n=metric(np.max, values[tracking, :, 1]),
        max_thrust_fraction=float(np.max(values[:, :, 4])),
        max_null_rms_n=metric(np.max, rms[window]),
        max_residual=metric(np.max, residual[np.isfinite(residual)]),
        guard=summary["payload_safety_reason"], landed=summary["validation_completed"],
        success=summary["success"], failure=summary["failure"],
        end_s=summary["final_time_s"], handoff_s=summary["handoff_time_s"])
    return metrics, (t, d23, rms, error, angle, reference, position, tracking)


def report(jobs, directory):
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib import pyplot as plt
    fig, axes = plt.subplots(4, 2, figsize=(11, 13), layout="constrained")
    colors = {"static_radial": "#3068AE", "potential_ch7": "#C85318"}
    results = []
    for path, case, mode in jobs:
        metrics, curves = data(path, case, mode)
        results.append(metrics)
        t, d23, rms, error, angle, reference, position, tracking = curves
        style = dict(label=mode, color=colors[mode], linewidth=1.6)
        if case == "figure_eight" and np.any(tracking):
            time = t[tracking] - t[tracking][0]
            path, goal = position[tracking], reference[tracking]
            axes[0, 0].plot(time, path[:, 0], **style)
            axes[0, 1].plot(time, path[:, 1], **style)
            if mode == MODES[-1]:
                for axis, ax in enumerate(axes[0]):
                    ax.plot(time, goal[:, axis], "--", color="#282E35", lw=1., label="Reference")
                    ax.axhline(0., color=".6", lw=.7)
            axes[1, 0].plot(time, error[tracking]*100., **style)
            axes[1, 1].plot(time, angle[tracking], **style)
        elif case.startswith("squeeze"):
            row = 2 if case == "squeeze_light" else 3
            sel = ((t > 21.5) & (t < 27.))
            axes[row, 0].plot(t[sel]-22., d23[sel], **style)
            axes[row, 1].plot(t[sel]-22., rms[sel]*1000., **style)
    with (directory / "comparison.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(results[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(results)
    fig.suptitle("Three-aircraft payload transport   /   MuJoCo   /   70 Hz", fontsize=16)
    for i, name in enumerate(["One figure eight", "One figure eight",
                              "15 mN squeeze", "50 mN squeeze"]):
        for j, ax in enumerate(axes[i]):
            labels = [("Payload X (m)", "Payload Y (m)"),
                      ("Position error (cm)", "Attitude error (deg)"),
                      ("CF4 to CF5 distance (m)", "Null force RMS (mN)")]
            ax.set_title(name + "   /   " + labels[min(i, 2)][j], loc="left", fontsize=11)
            ax.set_xlabel("Time from trajectory start (s)" if i < 2 else "Time from force onset (s)")
            ax.grid(True, color=".9")
            if i >= 2:
                ax.axvspan(0., 1.5, color="#EEF2F8", zorder=-1)
                ax.set_xlim(-.5, 5. if i == 2 else 1.5)
                if j == 0:
                    ax.axhline(.30, ls="--", lw=1., c="#922838", label="Distance guard")
            ax.legend(frameon=False, fontsize=9)
    fig.savefig(directory / "comparison.png", dpi=155)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--reuse", action="store_true")
    args = parser.parse_args()
    jobs = [(args.directory / (case + "_" + mode), case, mode)
            for case in CASES for mode in MODES]
    pending = [job for job in jobs if not args.reuse or not (job[0] / "summary.json").exists()]
    if pending:
        with get_context("spawn").Pool(args.jobs) as pool:
            pool.map(replay, pending)
    report(jobs, args.directory)


if __name__ == "__main__":
    main()
