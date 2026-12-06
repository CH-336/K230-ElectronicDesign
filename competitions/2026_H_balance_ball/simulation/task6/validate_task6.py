"""Independent validation and evidence generation for task-6 simulation."""

from __future__ import annotations

import argparse
import csv
import json
from collections import Counter, defaultdict
from dataclasses import asdict
from pathlib import Path
from random import Random
from statistics import mean
from typing import Dict, List, Tuple

import matplotlib.pyplot as plt

from task6_sim import (
    ControllerParams,
    DriveParams,
    InitialCondition,
    PlantParams,
    TrialResult,
    sample_scenario,
    simulate,
)


def quantile(values: List[float], probability: float) -> float:
    ordered = sorted(values)
    index = int(round(probability * (len(ordered) - 1)))
    return ordered[index]


def target_band(target: float) -> str:
    if target < -5.0:
        return "[-8,-5)"
    if target < -2.0:
        return "[-5,-2)"
    if target <= 2.0:
        return "[-2,+2]"
    if target <= 5.0:
        return "(+2,+5]"
    return "(+5,+8]"


def summarize(results: List[TrialResult]) -> Dict[str, object]:
    failures = [item for item in results if not item.success]
    errors = [item.maximum_abs_error_cm for item in results]
    bands: Dict[str, List[TrialResult]] = defaultdict(list)
    for item in results:
        bands[target_band(item.desired_target_cm)].append(item)
    return {
        "count": len(results),
        "pass_count": len(results) - len(failures),
        "pass_rate": (len(results) - len(failures)) / len(results),
        "failure_reasons": dict(Counter(item.reason for item in failures)),
        "maximum_abs_error_cm": max(errors),
        "p99_9_maximum_abs_error_cm": quantile(errors, 0.999),
        "p99_maximum_abs_error_cm": quantile(errors, 0.99),
        "p95_maximum_abs_error_cm": quantile(errors, 0.95),
        "mean_maximum_abs_error_cm": mean(errors),
        "mean_rms_error_cm": mean(item.rms_error_cm for item in results),
        "minimum_lap_time_s": min(item.lap_time_s for item in results),
        "maximum_lap_time_s": max(item.lap_time_s for item in results),
        "maximum_abs_relative_command_deg": max(
            item.maximum_abs_relative_command_deg for item in results
        ),
        "target_bands": {
            name: {
                "count": len(items),
                "pass_count": sum(item.success for item in items),
                "maximum_abs_error_cm": max(
                    item.maximum_abs_error_cm for item in items
                ),
            }
            for name, items in sorted(bands.items())
        },
    }


def run_batch(
    params: ControllerParams,
    seed: int,
    count: int,
    severity: float = 1.0,
    calibrated_level: bool = True,
) -> Tuple[List[TrialResult], List[tuple]]:
    rng = Random(seed)
    results = []
    scenarios = []
    for _ in range(count):
        scenario = sample_scenario(
            rng,
            severity=severity,
            calibrated_level=calibrated_level,
        )
        result = simulate(params, *scenario[:3], seed=scenario[3])
        results.append(result)
        scenarios.append(scenario)
    return results, scenarios


def save_trace_csv(path: Path, trace: Dict[str, List[float]]) -> None:
    fields = list(trace)
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(fields)
        writer.writerows(zip(*(trace[field] for field in fields)))


def plot_trace(path: Path, result: TrialResult, title: str) -> None:
    assert result.trace is not None
    trace = result.trace
    time = trace["time_s"]
    fig, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    axes[0].plot(time, trace["error_cm"], color="#1565c0", linewidth=1.1)
    axes[0].axhline(1.0, color="#c62828", linestyle="--", linewidth=1.0)
    axes[0].axhline(-1.0, color="#c62828", linestyle="--", linewidth=1.0)
    axes[0].set_ylabel("error (cm)")
    axes[0].grid(alpha=0.25)

    axes[1].plot(
        time, trace["drive_accel_cmps2"], label="plant disturbance",
        color="#ef6c00", linewidth=1.0,
    )
    axes[1].plot(
        time, trace["estimated_drive_accel_cmps2"],
        label="wheel-command estimate", color="#6a1b9a", linewidth=0.9,
    )
    axes[1].set_ylabel("accel (cm/s2)")
    axes[1].legend(loc="upper right", fontsize=8)
    axes[1].grid(alpha=0.25)

    axes[2].plot(
        time, trace["relative_command_deg"], color="#2e7d32", linewidth=1.0
    )
    axes[2].axhline(10.0, color="#777777", linestyle=":", linewidth=0.8)
    axes[2].axhline(-10.0, color="#777777", linestyle=":", linewidth=0.8)
    axes[2].set_ylabel("relative motor (deg)")
    axes[2].set_xlabel("lap time (s)")
    axes[2].grid(alpha=0.25)
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(path, dpi=160)
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--controller", type=Path,
        default=Path("tuned_controller_task6_final.json"),
    )
    parser.add_argument("--output-dir", type=Path, default=Path("results/final"))
    parser.add_argument("--count", type=int, default=10000)
    parser.add_argument("--seed", type=int, default=20260810)
    args = parser.parse_args()

    payload = json.loads(args.controller.read_text(encoding="utf-8"))
    params = ControllerParams(**payload["controller"])
    args.output_dir.mkdir(parents=True, exist_ok=True)

    primary, scenarios = run_batch(params, args.seed, args.count)
    primary_summary = summarize(primary)

    # H10T1J-equivalent hold gains are a cross-check, not a claim that its
    # saved project contains the task-5 car state machine.
    baseline_params = ControllerParams()
    baseline = [
        simulate(baseline_params, *scenario[:3], seed=scenario[3])
        for scenario in scenarios
    ]

    stress, _ = run_batch(
        params, args.seed + 10000, max(1000, args.count // 5), severity=1.15
    )
    uncalibrated, _ = run_batch(
        params,
        args.seed + 20000,
        max(1000, args.count // 5),
        calibrated_level=False,
    )

    worst_index = max(
        range(len(primary)), key=lambda index: primary[index].maximum_abs_error_cm
    )
    worst_scenario = scenarios[worst_index]
    worst = simulate(
        params, *worst_scenario[:3], seed=worst_scenario[3], record=True
    )

    nominal = simulate(
        params,
        PlantParams(),
        DriveParams(
            lap_time_s=26.0,
            feedforward_delay_s=-0.040,
            feedforward_noise_cmps2=0.15,
        ),
        InitialCondition(desired_target_cm=5.0),
        seed=args.seed + 30000,
        record=True,
    )

    assert worst.trace is not None and nominal.trace is not None
    save_trace_csv(args.output_dir / "worst_primary_trace.csv", worst.trace)
    save_trace_csv(args.output_dir / "nominal_trace.csv", nominal.trace)
    plot_trace(
        args.output_dir / "worst_primary_trace.png",
        worst,
        "Task 6 independent validation: worst primary sample",
    )
    plot_trace(
        args.output_dir / "nominal_trace.png",
        nominal,
        "Task 6 nominal 26 s lap, target +5 cm",
    )

    report = {
        "status": "SIMULATION_ONLY_NOT_HARDWARE_PROOF",
        "controller_source": str(args.controller),
        "primary_seed": args.seed,
        "criteria": {
            "lap_time_s": "<= 30.0",
            "entire_lap_absolute_error_cm": "< 1.0",
            "target_range_cm": "[-8.0, +8.0]",
            "calibrated_level_residual_deg": "[-0.18, +0.18]",
        },
        "model_boundary": {
            "line_following": (
                "lap time and wheel-command disturbance schedule only; saved "
                "line sensor/A-point source was not available"
            ),
            "feedforward": (
                "estimated from wheel speed/differential commands with "
                "0--80 ms typical lead, up to 20 ms lag, scale/bias/noise errors"
            ),
            "unpredictable_collision": (
                "not guaranteed; severe floor impacts require a separate test"
            ),
        },
        "controller": asdict(params),
        "primary": primary_summary,
        "h10t1j_gain_baseline_same_scenarios": summarize(baseline),
        "severity_1p15": summarize(stress),
        "uncalibrated_level_plus_minus_0p8deg": summarize(uncalibrated),
        "nominal": nominal.summary(),
        "worst_primary": worst.summary(),
        "worst_primary_plant": asdict(worst_scenario[0]),
        "worst_primary_drive": asdict(worst_scenario[1]),
        "worst_primary_initial": asdict(worst_scenario[2]),
    }
    (args.output_dir / "validation_summary.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(report["primary"], ensure_ascii=False, indent=2))
    print("baseline", json.dumps(report["h10t1j_gain_baseline_same_scenarios"]))
    print("stress", json.dumps(report["severity_1p15"]))
    print("uncalibrated", json.dumps(report["uncalibrated_level_plus_minus_0p8deg"]))
    print(f"saved={args.output_dir / 'validation_summary.json'}")


if __name__ == "__main__":
    main()
