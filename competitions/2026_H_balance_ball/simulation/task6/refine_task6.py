"""Adversarial refinement for task-6 one-target hold parameters."""

from __future__ import annotations

import argparse
import json
from dataclasses import asdict, replace
from pathlib import Path
from random import Random
from statistics import mean

from task6_sim import ControllerParams, result_cost, sample_scenario, simulate


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--screening-count", type=int, default=1800)
    parser.add_argument("--adversarial-count", type=int, default=56)
    parser.add_argument("--candidate-count", type=int, default=220)
    parser.add_argument("--validation-count", type=int, default=2000)
    parser.add_argument("--seed", type=int, default=20260802)
    args = parser.parse_args()

    source = json.loads(args.input.read_text(encoding="utf-8"))
    baseline = ControllerParams(**source["controller"])
    rng = Random(args.seed)

    screening = [sample_scenario(rng) for _ in range(args.screening_count)]
    ranked = []
    for scenario in screening:
        result = simulate(baseline, *scenario[:3], seed=scenario[3])
        ranked.append((result.maximum_abs_error_cm, scenario))
    ranked.sort(key=lambda item: item[0], reverse=True)
    adversarial = [item[1] for item in ranked[: args.adversarial_count]]
    # Mix in unseen ordinary cases so the search cannot solve only the tails.
    design = adversarial + [sample_scenario(rng) for _ in range(24)]

    candidates = [baseline]
    for _ in range(args.candidate_count - 1):
        candidates.append(
            replace(
                baseline,
                kp=rng.uniform(3.2, 5.6),
                kd=rng.uniform(3.5, 6.2),
                ki=rng.uniform(0.7, 2.2),
                integral_limit_deg=rng.uniform(2.0, 4.5),
                static_min_positive_deg=rng.uniform(5.8, 7.2),
                static_min_negative_deg=rng.uniform(4.2, 5.6),
                static_error_cm=rng.uniform(0.12, 0.38),
                static_speed_cmps=rng.uniform(0.35, 0.95),
                quiet_error_cm=rng.uniform(0.035, 0.14),
                relative_motor_limit_deg=rng.uniform(8.2, 10.0),
                slew_deg_per_second=rng.uniform(180.0, 300.0),
                velocity_filter_alpha=rng.uniform(0.45, 0.80),
                drive_feedforward_deg_per_cmps2=rng.uniform(0.55, 1.00),
            )
        )

    best = baseline
    best_score = float("inf")
    best_design_results = []
    for index, params in enumerate(candidates):
        results = [
            simulate(params, *scenario[:3], seed=scenario[3])
            for scenario in design
        ]
        costs = sorted((result_cost(item) for item in results), reverse=True)
        failures = sum(not item.success for item in results)
        score = (
            mean(costs)
            + 1.1 * mean(costs[: args.adversarial_count // 2])
            + 150.0 * failures / len(results)
            + 40.0 * max(item.maximum_abs_error_cm for item in results)
        )
        if score < best_score:
            best = params
            best_score = score
            best_design_results = results
            print(
                f"candidate={index} score={score:.5f} "
                f"fail={failures}/{len(results)} "
                f"max={max(item.maximum_abs_error_cm for item in results):.4f}",
                flush=True,
            )

    validation_rng = Random(args.seed + 1000)
    validation = []
    for _ in range(args.validation_count):
        scenario = sample_scenario(validation_rng)
        validation.append(
            simulate(best, *scenario[:3], seed=scenario[3])
        )
    failures = [item for item in validation if not item.success]

    payload = {
        "status": "SIMULATION_CANDIDATE_ONLY",
        "source": str(args.input),
        "seed": args.seed,
        "refinement": {
            "screening_count": args.screening_count,
            "adversarial_count": args.adversarial_count,
            "ordinary_design_count": 24,
            "candidate_count": args.candidate_count,
            "best_score": best_score,
            "design_pass_count": sum(
                item.success for item in best_design_results
            ),
            "design_count": len(best_design_results),
            "design_maximum_abs_error_cm": max(
                item.maximum_abs_error_cm for item in best_design_results
            ),
        },
        "controller": asdict(best),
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
