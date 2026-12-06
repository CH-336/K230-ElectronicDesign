"""Compare STM32 absolute-position command cadence under common task-6 trials.

The 20 ms ball-control calculation is deliberately held constant.  Only the
motor command acceptance cadence changes here.  The model includes the task-6
wheel-command disturbance/feedforward interface; the saved STM32 candidates do
not yet receive a real wheel command, so this remains simulation evidence.
"""

from __future__ import annotations

import argparse
import json
from dataclasses import asdict, replace
from pathlib import Path
from random import Random
from statistics import mean
from typing import Dict, List

from task6_sim import ControllerParams, TrialResult, sample_scenario, simulate


def percentile(values: List[float], fraction: float) -> float:
    ordered = sorted(values)
    return ordered[round((len(ordered) - 1) * fraction)]


def summarize(results: List[TrialResult]) -> Dict[str, object]:
    failures = [item for item in results if not item.success]
    maxima = [item.maximum_abs_error_cm for item in results]
    return {
        "count": len(results),
        "pass_count": len(results) - len(failures),
        "pass_rate": (len(results) - len(failures)) / len(results),
        "maximum_abs_error_cm": max(maxima),
        "p99_maximum_abs_error_cm": percentile(maxima, 0.99),
        "p95_maximum_abs_error_cm": percentile(maxima, 0.95),
        "mean_maximum_abs_error_cm": mean(maxima),
        "maximum_lap_time_s": max(item.lap_time_s for item in results),
        "failure_reasons": sorted({item.reason for item in failures}),
    }


def run_common_scenarios(
    params: ControllerParams, periods_ms: List[int], count: int, seed: int
) -> Dict[str, Dict[str, object]]:
    rng = Random(seed)
    scenarios = [sample_scenario(rng) for _ in range(count)]
    report: Dict[str, Dict[str, object]] = {}
    for period_ms in periods_ms:
        results = []
        for plant, drive, initial, scenario_seed in scenarios:
            period_plant = replace(plant, command_period_s=period_ms / 1000.0)
            results.append(
                simulate(params, period_plant, drive, initial, seed=scenario_seed)
            )
        report[str(period_ms)] = summarize(results)
        print(period_ms, json.dumps(report[str(period_ms)], ensure_ascii=False))
    return report


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--controller", type=Path, default=Path("tuned_controller_task6_final.json")
    )
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--count", type=int, default=2000)
    parser.add_argument("--selected-count", type=int, default=10000)
    parser.add_argument("--seed", type=int, default=20260801)
    parser.add_argument("--periods-ms", type=int, nargs="+", default=[20, 25, 30, 40, 50])
    args = parser.parse_args()

    source = json.loads(args.controller.read_text(encoding="utf-8"))
    params = ControllerParams(**source["controller"])
    comparison = run_common_scenarios(params, args.periods_ms, args.count, args.seed)

    # Rank by pass count, then maximum error, then cadence.  The final tie-break
    # prefers the less busy motor UART, which is useful only when quality ties.
    chosen_ms = min(
        args.periods_ms,
        key=lambda value: (
            -int(comparison[str(value)]["pass_count"]),
            float(comparison[str(value)]["maximum_abs_error_cm"]),
            -value,
        ),
    )
    confirmation = run_common_scenarios(
        params, [chosen_ms], args.selected_count, args.seed + 100000
    )[str(chosen_ms)]
    report = {
        "status": "SIMULATION_ONLY_NOT_HARDWARE_PROOF",
        "purpose": "Select STM32 motor absolute-position command cadence; control calculation remains 20 ms.",
        "controller_source": str(args.controller),
        "model_boundary": (
            "Wheel-command disturbance/feedforward is modeled.  It must be connected "
            "to the actual line-following code before this is a full-lap firmware claim."
        ),
        "criteria": {"lap_time_s": "<= 30.0", "whole_lap_abs_error_cm": "< 1.0"},
        "common_random_scenarios": {"seed": args.seed, "count_per_period": args.count},
        "periods_ms": comparison,
        "selected_period_ms": chosen_ms,
        "independent_selected_confirmation": {
            "seed": args.seed + 100000,
            "count": args.selected_count,
            "summary": confirmation,
        },
        "selection_rule": "max pass count, then lower maximum error; exact ties prefer slower UART cadence.",
        "controller": asdict(params),
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("selected", chosen_ms, json.dumps(confirmation, ensure_ascii=False))


if __name__ == "__main__":
    main()
