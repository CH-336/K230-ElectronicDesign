"""Robust parameter search for the independent task-6 hold simulation."""

from __future__ import annotations

import argparse
import json
from dataclasses import asdict
from pathlib import Path
from random import Random
from statistics import mean

from scipy.optimize import differential_evolution

from task6_sim import (
    ControllerParams,
    controller_from_vector,
    result_cost,
    sample_scenario,
    simulate,
)


BOUNDS = (
    (1.2, 4.8),       # kp
    (1.0, 4.0),       # kd
    (0.15, 2.2),      # ki
    (1.2, 5.0),       # integral limit
    (5.2, 7.2),       # positive breakaway command
    (3.3, 5.4),       # negative breakaway command
    (0.18, 0.70),     # static error
    (0.30, 1.20),     # static speed
    (0.02, 0.18),     # quiet error
    (7.0, 10.0),      # relative motor limit
    (80.0, 220.0),    # slew rate
    (0.25, 0.65),     # velocity filter alpha
    (0.45, 1.05),     # wheel-command disturbance feedforward
)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--iterations", type=int, default=24)
    parser.add_argument("--population", type=int, default=6)
    parser.add_argument("--design-count", type=int, default=32)
    parser.add_argument("--validation-count", type=int, default=1000)
    parser.add_argument("--seed", type=int, default=20260801)
    parser.add_argument(
        "--output", type=Path, default=Path("tuned_controller_task6.json")
    )
    args = parser.parse_args()

    design_rng = Random(args.seed)
    design = [sample_scenario(design_rng) for _ in range(args.design_count)]

    evaluations = 0
    best_seen = float("inf")

    def objective(vector) -> float:
        nonlocal evaluations, best_seen
        params = controller_from_vector(list(vector))
        costs = []
        max_errors = []
        failures = 0
        for plant, drive, initial, trial_seed in design:
            result = simulate(params, plant, drive, initial, seed=trial_seed)
            costs.append(result_cost(result))
            max_errors.append(result.maximum_abs_error_cm)
            failures += int(not result.success)
        # Tail emphasis is important because the official rule is a hard
        # maximum, not an average-error metric.
        ordered = sorted(costs, reverse=True)
        score = mean(costs) + 0.55 * mean(ordered[: max(4, len(ordered) // 5)])
        score += 90.0 * failures / len(design)
        score += 18.0 * max(max_errors)
        evaluations += 1
        if score < best_seen:
            best_seen = score
            print(
                f"eval={evaluations} score={score:.5f} "
                f"fail={failures}/{len(design)} max={max(max_errors):.4f}",
                flush=True,
            )
        return score

    result = differential_evolution(
        objective,
        bounds=BOUNDS,
        seed=args.seed + 1,
        maxiter=args.iterations,
        popsize=args.population,
        polish=True,
        updating="immediate",
        workers=1,
        tol=0.002,
    )
    params = controller_from_vector(list(result.x))

    validation_rng = Random(args.seed + 1000)
    validation = []
    for _ in range(args.validation_count):
        plant, drive, initial, trial_seed = sample_scenario(validation_rng)
        validation.append(
            simulate(params, plant, drive, initial, seed=trial_seed)
        )

    failures = [item for item in validation if not item.success]
    payload = {
        "status": "SIMULATION_CANDIDATE_ONLY",
        "seed": args.seed,
        "optimizer": {
            "iterations": args.iterations,
            "population": args.population,
            "design_count": args.design_count,
            "evaluations": evaluations,
            "objective": float(result.fun),
            "success": bool(result.success),
            "message": str(result.message),
        },
        "controller": asdict(params),
        "validation": {
            "count": len(validation),
            "pass_count": len(validation) - len(failures),
            "pass_rate": (len(validation) - len(failures)) / len(validation),
            "maximum_abs_error_cm": max(
                item.maximum_abs_error_cm for item in validation
            ),
            "mean_maximum_abs_error_cm": mean(
                item.maximum_abs_error_cm for item in validation
            ),
            "mean_rms_error_cm": mean(item.rms_error_cm for item in validation),
            "maximum_lap_time_s": max(item.lap_time_s for item in validation),
            "failure_reasons": {
                reason: sum(item.reason == reason for item in failures)
                for reason in sorted({item.reason for item in failures})
            },
        },
    }
    args.output.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(payload["validation"], ensure_ascii=False, indent=2))
    print(f"saved={args.output}")


if __name__ == "__main__":
    main()
