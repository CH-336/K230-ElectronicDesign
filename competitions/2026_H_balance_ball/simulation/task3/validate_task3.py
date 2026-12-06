"""Independent Monte Carlo validation and plots for a tuned controller."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
from collections import Counter
from dataclasses import fields
from pathlib import Path
from random import Random
from statistics import mean

import matplotlib.pyplot as plt

from task3_sim import (
    ControllerParams,
    PlantParams,
    result_cost,
    sample_plant,
    simulate,
    simulate_h09,
)


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for block in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest().upper()


def load_controller(path: Path) -> ControllerParams:
    payload = json.loads(path.read_text(encoding="utf-8"))
    source = payload["controller"]
    allowed = {field.name for field in fields(ControllerParams)}
    return ControllerParams(**{
        key: float(value) for key, value in source.items() if key in allowed
    })


def plot_trace(path: Path, title: str, result) -> None:
    trace = result.trace
    if trace is None:
        raise ValueError("recorded trace required")
    t = trace["time_s"]
    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    axes[0].plot(t, trace["x_cm"], label="actual x", linewidth=1.6)
    axes[0].plot(t, trace["vision_x_cm"], label="filtered K230 x", alpha=0.8)
    axes[0].axhline(5.0, color="tab:green", linestyle="--")
    axes[0].axhline(-5.0, color="tab:green", linestyle="--")
    axes[0].fill_between(t, 4.0, 6.0, color="tab:green", alpha=0.08)
    axes[0].fill_between(t, -6.0, -4.0, color="tab:green", alpha=0.08)
    axes[0].set_ylabel("position (cm)")
    axes[0].legend(loc="best")
    axes[0].grid(True, alpha=0.25)

    axes[1].plot(t, trace["v_cmps"], label="actual v")
    axes[1].plot(t, trace["vision_v_cmps"], label="filtered v", alpha=0.75)
    axes[1].plot(
        t, trace["vision_v_long_cmps"], label="120 ms qualifier v", alpha=0.8
    )
    axes[1].set_ylabel("speed (cm/s)")
    axes[1].legend(loc="best")
    axes[1].grid(True, alpha=0.25)

    axes[2].plot(t, trace["relative_command_deg"], label="relative command")
    axes[2].plot(t, trace["linkage_tilt_deg"], label="linkage tilt")
    axes[2].plot(t, trace["motor_abs_deg"], label="absolute motor")
    axes[2].axhline(10.0, color="tab:red", linestyle=":", alpha=0.6)
    axes[2].axhline(-10.0, color="tab:red", linestyle=":", alpha=0.6)
    axes[2].set_ylabel("angle (deg)")
    axes[2].set_xlabel("time (s)")
    axes[2].legend(loc="best")
    axes[2].grid(True, alpha=0.25)
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(path, dpi=160)
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("controller_json", type=Path)
    parser.add_argument("--count", type=int, default=10000)
    parser.add_argument("--seed", type=int, default=126031)
    parser.add_argument(
        "--output-dir", type=Path,
        default=Path(__file__).with_name("results"),
    )
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    controller = load_controller(args.controller_json)

    rows = []
    plants = []
    results = []
    for index in range(args.count):
        plant = sample_plant(Random(args.seed + index))
        result = simulate(controller, plant, seed=args.seed * 1000 + index)
        plants.append(plant)
        results.append(result)
        rows.append({
            "index": index,
            "success": int(result.success),
            "reason": result.reason,
            "plus_time_s": result.plus_time_s,
            "finish_time_s": result.finish_time_s,
            "maximum_x_cm": result.maximum_x_cm,
            "minimum_x_cm": result.minimum_x_cm,
            "final_x_cm": result.final_x_cm,
            "final_v_cmps": result.final_v_cmps,
            "cost": result_cost(result),
        })

    with (args.output_dir / "monte_carlo_trials.csv").open(
        "w", encoding="utf-8", newline=""
    ) as target:
        writer = csv.DictWriter(target, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    finish_times = [
        result.finish_time_s for result in results
        if result.success and result.finish_time_s is not None
    ]
    h09_results = [
        simulate_h09(sample_plant(Random(args.seed + 200000 + index)),
                     seed=args.seed * 2000 + index)
        for index in range(min(1000, args.count))
    ]
    summary = {
        "status": "SIMULATION_ONLY",
        "controller_json": str(args.controller_json.resolve()),
        "controller_json_sha256": sha256(args.controller_json),
        "simulator_sha256": sha256(Path(__file__).with_name("task3_sim.py")),
        "count": args.count,
        "pass_count": int(sum(result.success for result in results)),
        "pass_rate": sum(result.success for result in results) / args.count,
        "reasons": dict(Counter(result.reason for result in results)),
        "finish_time_s": {
            "min": min(finish_times) if finish_times else None,
            "mean": mean(finish_times) if finish_times else None,
            "max": max(finish_times) if finish_times else None,
        },
        "maximum_x_cm": {
            "min": min(result.maximum_x_cm for result in results),
            "max": max(result.maximum_x_cm for result in results),
        },
        "minimum_x_cm": {
            "min": min(result.minimum_x_cm for result in results),
            "max": max(result.minimum_x_cm for result in results),
        },
        "h09_cross_check": {
            "count": len(h09_results),
            "pass_count": int(sum(item.success for item in h09_results)),
            "reasons": dict(Counter(item.reason for item in h09_results)),
        },
    }
    (args.output_dir / "validation_summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )

    nominal = simulate(controller, PlantParams(), seed=1, record=True)
    worst_index = max(range(len(results)), key=lambda i: result_cost(results[i]))
    worst = simulate(
        controller, plants[worst_index],
        seed=args.seed * 1000 + worst_index, record=True,
    )
    plot_trace(
        args.output_dir / "nominal_trace.png",
        "Task 3 nominal simulation", nominal,
    )
    plot_trace(
        args.output_dir / "worst_trace.png",
        f"Task 3 worst sampled trial #{worst_index}: {worst.reason}", worst,
    )
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
