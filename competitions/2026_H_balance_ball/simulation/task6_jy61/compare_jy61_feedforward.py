"""Tune bounded JY61 feedforward on common randomized task-6 scenarios."""

from __future__ import annotations

import argparse
import json
from dataclasses import asdict, replace
from pathlib import Path
from random import Random
from statistics import mean
from typing import Dict, List, Sequence, Tuple

from task6_jy61_sim import (
    ControllerParams,
    DriveParams,
    InitialCondition,
    PlantParams,
    TrialResult,
    sample_scenario,
    simulate,
)


Scenario = Tuple[PlantParams, DriveParams, InitialCondition, int]


def quantile(values: Sequence[float], probability: float) -> float:
    ordered = sorted(values)
    return ordered[int(round(probability * (len(ordered) - 1)))]


def summarize(results: Sequence[TrialResult]) -> Dict[str, float | int]:
    errors = [item.maximum_abs_error_cm for item in results]
    return {
        "count": len(results),
        "pass_count": sum(item.success for item in results),
        "maximum_abs_error_cm": max(errors),
        "p99_maximum_abs_error_cm": quantile(errors, 0.99),
        "p95_maximum_abs_error_cm": quantile(errors, 0.95),
        "mean_maximum_abs_error_cm": mean(errors),
        "mean_rms_error_cm": mean(item.rms_error_cm for item in results),
        "maximum_abs_feedforward_deg": max(
            item.maximum_abs_feedforward_deg for item in results
        ),
    }


def make_scenarios(seed: int, count: int, severity: float = 1.0) -> List[Scenario]:
    rng = Random(seed)
    scenarios: List[Scenario] = []
    for _ in range(count):
        plant, drive, initial, trial_seed = sample_scenario(
            rng,
            severity=severity,
        )
        scenarios.append(
            (
                replace(plant, command_period_s=0.025),
                drive,
                initial,
                trial_seed,
            )
        )
    return scenarios


def evaluate(params: ControllerParams, scenarios: Sequence[Scenario]) -> Dict[str, float | int]:
    results = [
        simulate(params, plant, drive, initial, seed=trial_seed)
        for plant, drive, initial, trial_seed in scenarios
    ]
    return summarize(results)


def rank_key(item: Dict[str, object]) -> tuple:
    summary = item["summary"]
    assert isinstance(summary, dict)
    return (
        -int(summary["pass_count"]),
        float(summary["p99_maximum_abs_error_cm"]),
        float(summary["maximum_abs_error_cm"]),
        float(summary["mean_maximum_abs_error_cm"]),
    )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--search-count", type=int, default=200)
    parser.add_argument("--validation-count", type=int, default=2000)
    parser.add_argument("--output", type=Path, default=Path("results/jy61_feedforward_comparison.json"))
    args = parser.parse_args()

    # H16's near-target holding law, command cadence and bilateral stiction
    # floor.  The simulation remains an approximation because H16 switches to
    # its H11 profile outside the terminal region.
    baseline = ControllerParams(
        kp=2.0,
        kd=1.6,
        ki=0.8,
        integral_limit_deg=2.5,
        static_min_positive_deg=7.0,
        static_min_negative_deg=7.0,
        static_error_cm=0.40,
        static_speed_cmps=0.50,
        quiet_error_cm=0.08,
        relative_motor_limit_deg=10.0,
        slew_deg_per_second=160.0,
        velocity_filter_alpha=0.40,
        imu_feedforward_deg_per_cmps2=0.0,
        imu_feedforward_limit_deg=0.0,
        imu_deadband_cmps2=0.50,
        imu_filter_alpha=0.30,
    )

    search_scenarios = make_scenarios(20260801, args.search_count)
    baseline_search = evaluate(baseline, search_scenarios)

    coarse: List[Dict[str, object]] = []
    for gain in (0.75, 1.00, 1.25, 1.50):
        for limit in (2.00, 2.50, 3.00, 3.50):
            params = replace(
                baseline,
                imu_feedforward_deg_per_cmps2=gain,
                imu_feedforward_limit_deg=limit,
            )
            coarse.append(
                {
                    "params": asdict(params),
                    "summary": evaluate(params, search_scenarios),
                }
            )
    coarse.sort(key=rank_key)
    coarse_best = ControllerParams(**coarse[0]["params"])
    print("coarse_best", json.dumps(coarse[0], ensure_ascii=False), flush=True)

    refined: List[Dict[str, object]] = []
    for deadband in (0.25, 0.50, 0.75):
        for alpha in (0.20, 0.35, 0.50):
            params = replace(
                coarse_best,
                imu_deadband_cmps2=deadband,
                imu_filter_alpha=alpha,
            )
            refined.append(
                {
                    "params": asdict(params),
                    "summary": evaluate(params, search_scenarios),
                }
            )
    refined.sort(key=rank_key)
    best = ControllerParams(**refined[0]["params"])
    print("refined_best", json.dumps(refined[0], ensure_ascii=False), flush=True)

    validation_scenarios = make_scenarios(20270801, args.validation_count)
    stress_scenarios = make_scenarios(
        20280801,
        max(500, args.validation_count // 2),
        severity=1.15,
    )
    report = {
        "status": "SIMULATION_ONLY_NOT_HARDWARE_PROOF",
        "model": {
            "architecture": "JY61 on STM32 USART2; no MSP wheel-command input",
            "stationary_bias_calibration": "one-second prehold, at least 10 valid samples",
            "sample_period_s": "random 0.008--0.020",
            "latency_s": "random 0.006--0.025, always reactive and never predictive",
            "quantisation_cmps2": 0.48,
            "noise_std_cmps2": "random 0.25--0.90",
            "vibration_cmps2": "random 0.15--1.20 at 8--28 Hz",
            "bias_cmps2": "random -1.5--+1.5, estimated during prehold",
            "drop_probability": "random 0--0.015 per sample",
            "firmware_boundary": "near-target H16 hold law; H11 far-profile switch not reproduced exactly",
        },
        "selection_rule": "maximum passes, then lower p99, worst and mean maximum error",
        "search": {
            "seed": 20260801,
            "count": args.search_count,
            "baseline": baseline_search,
            "coarse_best_five": coarse[:5],
            "refined_all": refined,
        },
        "selected_controller": asdict(best),
        "independent_validation": {
            "seed": 20270801,
            "count": args.validation_count,
            "baseline": evaluate(baseline, validation_scenarios),
            "selected": evaluate(best, validation_scenarios),
        },
        "severity_1p15": {
            "seed": 20280801,
            "count": len(stress_scenarios),
            "baseline": evaluate(baseline, stress_scenarios),
            "selected": evaluate(best, stress_scenarios),
        },
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(report["selected_controller"], indent=2))
    print(json.dumps(report["independent_validation"], indent=2))
    print(json.dumps(report["severity_1p15"], indent=2))
    print(f"saved={args.output}")


if __name__ == "__main__":
    main()
