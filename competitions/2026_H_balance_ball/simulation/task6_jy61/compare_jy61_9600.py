"""Retune JY61 compensation for the measured 9600-baud, about-10-Hz stream."""

from __future__ import annotations

import argparse
import json
from dataclasses import asdict, replace
from pathlib import Path
from random import Random
from typing import Dict, List

from compare_jy61_feedforward import Scenario, evaluate, make_scenarios, rank_key
from task6_jy61_sim import ControllerParams


def make_9600_scenarios(
    seed: int,
    count: int,
    severity: float = 1.0,
) -> List[Scenario]:
    scenarios = make_scenarios(seed, count, severity=severity)
    rng = Random(seed ^ 0x9600)
    adjusted: List[Scenario] = []
    for plant, drive, initial, trial_seed in scenarios:
        adjusted.append(
            (
                plant,
                replace(
                    drive,
                    # COM3 capture: roughly 14 acceleration frames in 1.5 s.
                    imu_sample_period_s=rng.uniform(0.090, 0.115),
                    # One 11-byte frame needs about 11.5 ms at 9600 baud.
                    imu_latency_s=rng.uniform(0.011, 0.025),
                ),
                # Ten samples in one second is marginal at the measured rate.
                replace(initial, prehold_s=1.5),
                trial_seed,
            )
        )
    return adjusted


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--search-count", type=int, default=120)
    parser.add_argument("--validation-count", type=int, default=2000)
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("results/jy61_9600_comparison.json"),
    )
    args = parser.parse_args()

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
        imu_filter_alpha=0.50,
        imu_fresh_timeout_s=0.250,
    )

    search_scenarios = make_9600_scenarios(20260960, args.search_count)
    candidates: List[Dict[str, object]] = []
    for gain in (0.05, 0.10, 0.20, 0.40, 0.75):
        for limit in (0.50, 1.00, 1.50, 2.00):
            params = replace(
                baseline,
                imu_feedforward_deg_per_cmps2=gain,
                imu_feedforward_limit_deg=limit,
            )
            candidates.append(
                {
                    "params": asdict(params),
                    "summary": evaluate(params, search_scenarios),
                }
            )
    candidates.sort(key=rank_key)
    coarse = ControllerParams(**candidates[0]["params"])
    print("coarse_best", json.dumps(candidates[0]), flush=True)

    refined: List[Dict[str, object]] = []
    for deadband in (0.25, 0.50, 0.75):
        for alpha in (0.35, 0.50, 0.70):
            params = replace(
                coarse,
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
    selected = ControllerParams(**refined[0]["params"])
    print("refined_best", json.dumps(refined[0]), flush=True)

    validation = make_9600_scenarios(20270960, args.validation_count)
    stress = make_9600_scenarios(
        20280960,
        max(500, args.validation_count // 2),
        severity=1.15,
    )
    report = {
        "status": "SIMULATION_ONLY_NOT_HARDWARE_PROOF",
        "measured_input": {
            "serial_baud": 9600,
            "short_capture_acceleration_frames": "14 in 1.5 s",
            "model_sample_period_s": "random 0.090--0.115",
            "model_latency_s": "random 0.011--0.025",
            "stationary_prehold_s": 1.5,
            "fresh_timeout_s": 0.250,
        },
        "selection_rule": "maximum passes, then lower p99, worst and mean maximum error",
        "search": {
            "seed": 20260960,
            "count": args.search_count,
            "baseline": evaluate(baseline, search_scenarios),
            "coarse_best_five": candidates[:5],
            "refined_all": refined,
        },
        "selected_controller": asdict(selected),
        "independent_validation": {
            "seed": 20270960,
            "count": args.validation_count,
            "baseline": evaluate(baseline, validation),
            "selected": evaluate(selected, validation),
        },
        "severity_1p15": {
            "seed": 20280960,
            "count": len(stress),
            "baseline": evaluate(baseline, stress),
            "selected": evaluate(selected, stress),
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
