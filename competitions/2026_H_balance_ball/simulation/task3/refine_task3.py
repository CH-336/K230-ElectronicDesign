"""Adversarial refinement using failures not seen by the first search."""

from __future__ import annotations

import argparse
import json
from collections import Counter
from dataclasses import asdict, fields
from pathlib import Path
from random import Random
from statistics import mean

from scipy.optimize import differential_evolution

from task3_sim import (
    ControllerParams,
    controller_from_vector,
    result_cost,
    sample_plant,
    simulate,
)
from tune_task3 import design_plants, validate


def load_controller(path: Path) -> ControllerParams:
    payload = json.loads(path.read_text(encoding="utf-8"))
    allowed = {item.name for item in fields(ControllerParams)}
    return ControllerParams(**{
        key: float(value)
        for key, value in payload["controller"].items()
        if key in allowed
    })


def to_vector(p: ControllerParams):
    return [
        p.kp, p.kv, p.vmax_plus, p.vmax_minus,
        p.brake_accel_plus, p.brake_accel_minus, p.stop_margin_cm,
        p.friction_feedforward_deg, p.static_min_positive_deg,
        p.static_min_negative_deg, p.integral_gain, p.integral_limit_deg,
        p.terminal_distance_cm, p.terminal_motor_limit_deg,
        p.final_window_cm, p.final_speed_cmps,
    ]


GLOBAL_LIMITS = [
    (0.0, 1.8), (1.5, 5.5), (3.5, 8.5), (5.5, 12.5),
    (1.5, 6.5), (2.0, 8.5), (0.18, 0.72), (0.0, 2.0),
    (5.8, 7.3), (3.9, 5.7), (0.15, 2.0), (0.8, 3.8),
    (0.55, 1.50), (5.8, 9.8), (0.60, 0.86), (1.15, 2.25),
]

LOCAL_HALF_WIDTH = [
    0.45, 1.0, 1.5, 2.0, 1.5, 2.0, 0.16, 0.7,
    0.5, 0.6, 0.55, 0.9, 0.35, 1.2, 0.15, 0.55,
]


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("base_json", type=Path)
    parser.add_argument("--iterations", type=int, default=28)
    parser.add_argument("--population", type=int, default=5)
    parser.add_argument("--discovery-count", type=int, default=5000)
    parser.add_argument("--hard-count", type=int, default=80)
    parser.add_argument("--validation-count", type=int, default=10000)
    parser.add_argument("--seed", type=int, default=32603)
    parser.add_argument(
        "--output", type=Path,
        default=Path(__file__).with_name("tuned_controller_refined.json"),
    )
    args = parser.parse_args()
    baseline = load_controller(args.base_json)

    discovery = []
    for index in range(args.discovery_count):
        plant = sample_plant(Random(args.seed + index))
        sim_seed = args.seed * 1000 + index
        result = simulate(baseline, plant, seed=sim_seed)
        discovery.append((result_cost(result), plant, sim_seed, result.reason))
    discovery.sort(key=lambda item: item[0], reverse=True)
    hard_cases = [
        (plant, sim_seed)
        for _, plant, sim_seed, _ in discovery[:args.hard_count]
    ]
    corner_cases = [
        (plant, args.seed * 2000 + index)
        for index, plant in enumerate(design_plants(24, args.seed + 100000))
    ]
    cases = hard_cases + corner_cases
    print(
        "discovery_reasons=",
        dict(Counter(reason for _, _, _, reason in discovery)),
        "selected_cases=", len(cases), flush=True,
    )

    center = to_vector(baseline)
    bounds = []
    for value, half_width, limits in zip(center, LOCAL_HALF_WIDTH, GLOBAL_LIMITS):
        bounds.append((
            max(limits[0], value - half_width),
            min(limits[1], value + half_width),
        ))

    def objective(values):
        controller = controller_from_vector(list(values))
        results = [
            simulate(controller, plant, seed=sim_seed)
            for plant, sim_seed in cases
        ]
        costs = sorted(result_cost(result) for result in results)
        failures = sum(not result.success for result in results)
        tail = costs[max(0, len(costs) * 3 // 4):]
        return mean(costs) + 2.0 * mean(tail) + 35.0 * failures

    generation = 0

    def callback(vector, convergence):
        nonlocal generation
        generation += 1
        if generation == 1 or generation % 4 == 0:
            print(
                f"generation={generation} score={objective(vector):.3f} "
                f"convergence={convergence:.5f}", flush=True,
            )
        return False

    result = differential_evolution(
        objective, bounds, seed=args.seed, maxiter=args.iterations,
        popsize=args.population, callback=callback, polish=True,
        updating="immediate", workers=1, tol=0.003, atol=0.1,
    )
    controller = controller_from_vector(list(result.x))
    case_results = [
        simulate(controller, plant, seed=sim_seed)
        for plant, sim_seed in cases
    ]
    payload = {
        "status": "SIMULATION_CANDIDATE_ONLY",
        "base_json": str(args.base_json.resolve()),
        "objective": float(result.fun),
        "optimizer_message": str(result.message),
        "controller": {
            key: float(value) for key, value in asdict(controller).items()
        },
        "adversarial_cases": {
            "count": len(cases),
            "pass_count": int(sum(item.success for item in case_results)),
            "reasons": dict(Counter(item.reason for item in case_results)),
        },
        "validation": validate(
            controller, args.seed + 200000, args.validation_count
        ),
    }
    args.output.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(payload, ensure_ascii=False, indent=2), flush=True)


if __name__ == "__main__":
    main()
