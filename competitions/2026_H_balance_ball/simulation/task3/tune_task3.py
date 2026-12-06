"""Search task-3 controller parameters over a fixed uncertainty ensemble."""

from __future__ import annotations

import argparse
import json
from collections import Counter
from dataclasses import asdict, replace
from pathlib import Path
from random import Random
from statistics import mean
from typing import List

from scipy.optimize import differential_evolution

from task3_sim import (
    ControllerParams,
    PlantParams,
    controller_from_vector,
    result_cost,
    sample_plant,
    simulate,
)


BOUNDS = [
    (0.0, 1.5),    # kp
    (2.0, 5.0),    # kv
    (3.5, 8.0),    # vmax_plus
    (5.5, 12.0),   # vmax_minus
    (1.5, 6.0),    # brake_accel_plus
    (2.0, 8.0),    # brake_accel_minus
    (0.20, 0.70),  # stop_margin_cm
    (0.0, 1.8),    # friction feedforward
    (5.8, 7.2),    # positive breakaway command
    (4.0, 5.6),    # negative breakaway command
    (0.2, 1.8),    # integral gain
    (1.0, 3.5),    # integral limit
    (0.65, 1.45),  # terminal capture distance
    (6.0, 9.5),    # terminal motor limit
    (0.60, 0.84),  # final measured position window
    (1.20, 2.20),  # 120 ms final speed window
]


def design_plants(count: int, seed: int) -> List[PlantParams]:
    plants = [sample_plant(Random(seed + i)) for i in range(count)]
    # Deterministic corners prevent the optimizer from relying only on lucky
    # random combinations.
    plants.extend(
        [
            PlantParams(
                accel_gain=0.73,
                viscous_damping=0.52,
                dynamic_friction_deg=0.83,
                breakaway_positive_deg=5.65,
                breakaway_negative_deg=3.85,
                local_stiction_extra_deg=0.90,
                actuator_tau_s=0.10,
                command_delay_s=0.095,
                linkage_backlash_deg=0.40,
                vision_latency_s=0.050,
                vision_noise_cm=0.055,
                vision_scale=0.985,
                vision_offset_cm=0.08,
            ),
            PlantParams(
                accel_gain=1.43,
                viscous_damping=0.16,
                dynamic_friction_deg=0.33,
                breakaway_positive_deg=4.25,
                breakaway_negative_deg=2.75,
                local_stiction_extra_deg=0.0,
                level_error_deg=-0.25,
                actuator_tau_s=0.040,
                command_delay_s=0.045,
                linkage_backlash_deg=0.10,
                vision_latency_s=0.020,
                vision_noise_cm=0.015,
                vision_scale=1.015,
                vision_offset_cm=-0.08,
            ),
            PlantParams(
                accel_gain=1.30,
                viscous_damping=0.20,
                dynamic_friction_deg=0.40,
                breakaway_positive_deg=5.50,
                breakaway_negative_deg=3.75,
                local_stiction_extra_deg=0.75,
                level_error_deg=0.25,
                track_bias_deg=0.20,
                track_wave_deg=0.35,
                actuator_tau_s=0.095,
                command_delay_s=0.095,
                linkage_backlash_deg=0.40,
                vision_latency_s=0.050,
                vision_noise_cm=0.055,
            ),
            PlantParams(
                accel_gain=0.80,
                viscous_damping=0.45,
                dynamic_friction_deg=0.75,
                breakaway_positive_deg=4.4,
                breakaway_negative_deg=2.9,
                local_stiction_extra_deg=0.30,
                level_error_deg=-0.25,
                track_bias_deg=-0.20,
                track_wave_deg=0.35,
                actuator_tau_s=0.040,
                command_delay_s=0.045,
                linkage_backlash_deg=0.10,
                vision_latency_s=0.020,
                vision_noise_cm=0.015,
            ),
        ]
    )
    return plants


def objective_factory(plants: List[PlantParams], seed: int):
    def objective(values) -> float:
        controller = controller_from_vector(list(values))
        results = [
            simulate(controller, plant, seed=seed * 1000 + index)
            for index, plant in enumerate(plants)
        ]
        costs = sorted(result_cost(result) for result in results)
        failures = sum(not result.success for result in results)
        tail = costs[max(0, len(costs) * 3 // 4):]
        # Optimize the tail more strongly than the easy nominal cases.
        return mean(costs) + 1.6 * mean(tail) + 28.0 * failures

    return objective


def validate(controller: ControllerParams, seed: int, count: int):
    plants = [sample_plant(Random(seed + i)) for i in range(count)]
    results = [
        simulate(controller, plant, seed=seed * 1000 + i)
        for i, plant in enumerate(plants)
    ]
    finish_times = [
        result.finish_time_s for result in results
        if result.success and result.finish_time_s is not None
    ]
    pass_count = int(sum(result.success for result in results))
    return {
        "count": count,
        "pass_count": pass_count,
        "pass_rate": pass_count / count,
        "reasons": dict(Counter(result.reason for result in results)),
        "finish_time_min_s": min(finish_times) if finish_times else None,
        "finish_time_mean_s": mean(finish_times) if finish_times else None,
        "finish_time_max_s": max(finish_times) if finish_times else None,
        "maximum_x_range_cm": [
            min(result.maximum_x_cm for result in results),
            max(result.maximum_x_cm for result in results),
        ],
        "minimum_x_range_cm": [
            min(result.minimum_x_cm for result in results),
            max(result.minimum_x_cm for result in results),
        ],
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--iterations", type=int, default=45)
    parser.add_argument("--population", type=int, default=8)
    parser.add_argument("--design-count", type=int, default=28)
    parser.add_argument("--validation-count", type=int, default=1000)
    parser.add_argument("--seed", type=int, default=2603)
    parser.add_argument(
        "--output", type=Path,
        default=Path(__file__).with_name("tuned_controller.json"),
    )
    args = parser.parse_args()

    plants = design_plants(args.design_count, args.seed)
    objective = objective_factory(plants, args.seed)
    generation = 0

    def callback(vector, convergence) -> bool:
        nonlocal generation
        generation += 1
        if generation == 1 or generation % 5 == 0:
            score = objective(vector)
            print(
                f"generation={generation} score={score:.3f} "
                f"convergence={convergence:.5f}",
                flush=True,
            )
        return False

    result = differential_evolution(
        objective,
        BOUNDS,
        maxiter=args.iterations,
        popsize=args.population,
        seed=args.seed,
        callback=callback,
        polish=True,
        updating="immediate",
        workers=1,
        tol=0.003,
        atol=0.1,
    )
    controller = controller_from_vector(list(result.x))
    design_results = [
        simulate(controller, plant, seed=args.seed * 1000 + i)
        for i, plant in enumerate(plants)
    ]
    payload = {
        "status": "SIMULATION_CANDIDATE_ONLY",
        "optimizer_success": bool(result.success),
        "optimizer_message": str(result.message),
        "objective": float(result.fun),
        "controller": {
            key: float(value) for key, value in asdict(controller).items()
        },
        "design_ensemble": {
            "count": len(plants),
            "pass_count": int(sum(item.success for item in design_results)),
            "reasons": dict(Counter(item.reason for item in design_results)),
        },
        "validation": validate(
            controller, args.seed + 100000, args.validation_count
        ),
    }
    args.output.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(payload, ensure_ascii=False, indent=2), flush=True)


if __name__ == "__main__":
    main()
