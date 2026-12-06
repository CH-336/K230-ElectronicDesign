"""Uncertainty-aware simulator for 2026 H task 3.

The model is deliberately a *design model*, not a claim that the mechanism has
been identified exactly.  It combines the measured linkage geometry with the
effects that were visible in the COM7 trials: motor/command delay, asymmetric
breakaway, track slope error, position-dependent rolling resistance, and the
57 Hz K230 measurement/filter chain.

Positive K230 position and positive relative motor tilt both mean rightward
ball motion.  Absolute motor command level is -3.25 degrees, matching H10T1J.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from math import copysign, pi, sin, sqrt, tanh
from random import Random
from typing import Dict, List, Optional, Tuple


LEVEL_COMMAND_DEG = -3.25
ABSOLUTE_MOTOR_LIMIT_DEG = 14.0
CONTROL_PERIOD_S = 0.020
COMMAND_PERIOD_S = 0.050
VISION_PERIOD_S = 1.0 / 57.0

# Geometry-only gain for a solid ball rolling without slip.  Real gain is
# lower/variable, so PlantParams.accel_gain is sampled around a wider range.
GEOMETRY_ARM_RATIO = 35.0 / 236.0
GEOMETRY_ACCEL_GAIN_CMPS2_PER_MOTOR_DEG = (
    (5.0 / 7.0) * 981.0 * (pi / 180.0) * GEOMETRY_ARM_RATIO
)


@dataclass(frozen=True)
class PlantParams:
    accel_gain: float = 1.05
    viscous_damping: float = 0.32
    dynamic_friction_deg: float = 0.55
    breakaway_positive_deg: float = 5.4
    breakaway_negative_deg: float = 3.7
    local_stiction_extra_deg: float = 0.8
    level_error_deg: float = 0.0
    track_bias_deg: float = 0.0
    track_wave_deg: float = 0.25
    track_wave_phase: float = 0.0
    actuator_tau_s: float = 0.075
    command_delay_s: float = 0.070
    linkage_backlash_deg: float = 0.25
    vision_latency_s: float = 0.035
    vision_noise_cm: float = 0.035
    vision_scale: float = 1.0
    vision_offset_cm: float = 0.0
    drop_probability: float = 0.0


@dataclass(frozen=True)
class ControllerParams:
    kp: float = 0.25
    kv: float = 1.35
    vmax_plus: float = 7.0
    vmax_minus: float = 9.0
    brake_accel_plus: float = 10.0
    brake_accel_minus: float = 12.0
    stop_margin_cm: float = 0.08
    friction_feedforward_deg: float = 2.5
    static_min_positive_deg: float = 6.2
    static_min_negative_deg: float = 4.8
    static_error_cm: float = 0.32
    static_speed_cmps: float = 0.75
    terminal_distance_cm: float = 0.90
    terminal_motor_limit_deg: float = 8.0
    integral_gain: float = 0.55
    integral_limit_deg: float = 2.5
    relative_motor_limit_deg: float = 10.0
    slew_deg_per_second: float = 160.0
    plus_window_cm: float = 0.72
    plus_speed_cmps: float = 2.6
    plus_settle_s: float = 0.060
    final_window_cm: float = 0.62
    # Final qualification uses the separate ~120 ms low-noise estimate below.
    final_speed_cmps: float = 2.00
    final_settle_s: float = 0.300


@dataclass
class TrialResult:
    success: bool
    reason: str
    plus_time_s: Optional[float]
    finish_time_s: Optional[float]
    maximum_x_cm: float
    minimum_x_cm: float
    final_x_cm: float
    final_v_cmps: float
    maximum_abs_motor_command_deg: float
    phase: str
    trace: Optional[Dict[str, List[float]]] = None

    def summary(self) -> Dict[str, object]:
        result = asdict(self)
        result.pop("trace", None)
        return result


class VisionFilter:
    """Firmware-equivalent position and 45--85 ms velocity filtering."""

    def __init__(self) -> None:
        self.ready = False
        self.x = 0.0
        self.v = 0.0
        self.v_long = 0.0
        self.last_timestamp_s = 0.0
        self.history: List[Tuple[float, float]] = []
        self.valid_streak = 0

    def update(self, measured_x: Optional[float], timestamp_s: float) -> None:
        if measured_x is None:
            self.valid_streak = 0
            return
        self.valid_streak = min(255, self.valid_streak + 1)
        if (
            not self.ready
            or timestamp_s <= self.last_timestamp_s
            or timestamp_s - self.last_timestamp_s > 0.150
        ):
            self.ready = True
            self.x = measured_x
            self.v = 0.0
            self.v_long = 0.0
            self.last_timestamp_s = timestamp_s
            self.history = [(timestamp_s, measured_x)]
            return

        self.x += 0.65 * (measured_x - self.x)
        candidates = []
        for old_t, old_x in self.history:
            age = timestamp_s - old_t
            if 0.045 <= age <= 0.085:
                candidates.append((abs(age - 0.060), age, old_x))
        if candidates:
            _, age, old_x = min(candidates)
            raw_v = max(-40.0, min(40.0, (measured_x - old_x) / age))
            self.v += 0.40 * (raw_v - self.v)

        long_candidates = []
        for old_t, old_x in self.history:
            age = timestamp_s - old_t
            if 0.095 <= age <= 0.145:
                long_candidates.append((abs(age - 0.120), age, old_x))
        if long_candidates:
            _, age, old_x = min(long_candidates)
            raw_v_long = max(-30.0, min(30.0, (measured_x - old_x) / age))
            self.v_long += 0.30 * (raw_v_long - self.v_long)

        self.history.append((timestamp_s, measured_x))
        self.history = self.history[-10:]
        self.last_timestamp_s = timestamp_s


class ProfileController:
    """Velocity-profile controller intended for a direct STM32 port."""

    def __init__(self, params: ControllerParams) -> None:
        self.p = params
        self.phase = "plus"
        self.plus_qualifier_s: Optional[float] = None
        self.final_qualifier_s: Optional[float] = None
        self.plus_time_s: Optional[float] = None
        self.finish_time_s: Optional[float] = None
        self.integral_deg = 0.0
        self.ramped_relative_deg = 0.0
        self.raw_relative_deg = 0.0
        self.last_valid_measurement_s = 0.0

    @staticmethod
    def _sign(value: float) -> float:
        if value > 0.0:
            return 1.0
        if value < 0.0:
            return -1.0
        return 0.0

    def update(self, now_s: float, vision: VisionFilter) -> float:
        p = self.p
        if vision.ready and vision.valid_streak > 0:
            self.last_valid_measurement_s = vision.last_timestamp_s
        vision_fresh = (
            vision.ready
            and vision.valid_streak >= 3
            and now_s - self.last_valid_measurement_s <= 0.150
        )

        if not vision_fresh:
            self.raw_relative_deg = 0.0
            self.integral_deg = 0.0
        else:
            target = 5.0 if self.phase == "plus" else -5.0
            error = target - vision.x

            if self.phase == "plus":
                inside = (
                    abs(error) <= p.plus_window_cm
                    and abs(vision.v) <= p.plus_speed_cmps
                )
                if inside:
                    if self.plus_qualifier_s is None:
                        self.plus_qualifier_s = now_s
                    elif now_s - self.plus_qualifier_s >= p.plus_settle_s:
                        self.phase = "minus"
                        self.plus_time_s = now_s
                        self.plus_qualifier_s = None
                        target = -5.0
                        error = target - vision.x
                else:
                    self.plus_qualifier_s = None
            elif self.phase == "minus":
                inside = (
                    abs(error) <= p.final_window_cm
                    and abs(vision.v_long) <= p.final_speed_cmps
                )
                if inside:
                    if self.final_qualifier_s is None:
                        self.final_qualifier_s = now_s
                    elif now_s - self.final_qualifier_s >= p.final_settle_s:
                        self.phase = "done"
                        self.finish_time_s = now_s
                else:
                    self.final_qualifier_s = None

            if self.phase == "done":
                target = -5.0
                error = target - vision.x

            distance = abs(error)
            direction = self._sign(error)
            static_minimum = (
                p.static_min_positive_deg
                if direction >= 0.0
                else p.static_min_negative_deg
            )
            if self.phase == "done":
                # Once the official stability window has completed, stop the
                # aggressive velocity profile.  Holding level inside a
                # 0.55 cm deadband avoids re-kicking a ball that is already
                # safely within the official +/-1 cm tolerance.
                if distance <= 0.55 and abs(vision.v_long) <= 1.4:
                    self.raw_relative_deg = 0.0
                    self.integral_deg *= 0.90
                else:
                    self.integral_deg += (
                        p.integral_gain * error * CONTROL_PERIOD_S
                    )
                    self.integral_deg = max(
                        -p.integral_limit_deg,
                        min(p.integral_limit_deg, self.integral_deg),
                    )
                    self.raw_relative_deg = (
                        2.0 * error - 1.6 * vision.v + self.integral_deg
                    )
                    if (
                        distance > 0.65
                        and abs(vision.v) < 0.55
                        and abs(self.raw_relative_deg) < static_minimum
                    ):
                        self.raw_relative_deg = direction * static_minimum
            else:
                if distance <= p.terminal_distance_cm:
                    # Terminal capture deliberately uses the already
                    # hardware-exercised H10 2.0/1.6 law and a smaller cap.
                    # The outer profile may use +/-10 degrees for transit,
                    # but that is too aggressive with delayed velocity close
                    # to the scoring point.
                    if self.phase != "plus" and abs(vision.v) <= 2.0:
                        self.integral_deg += (
                            p.integral_gain * error * CONTROL_PERIOD_S
                        )
                        self.integral_deg = max(
                            -p.integral_limit_deg,
                            min(p.integral_limit_deg, self.integral_deg),
                        )
                    else:
                        self.integral_deg *= 0.92
                    self.raw_relative_deg = (
                        2.0 * error - 1.6 * vision.v + self.integral_deg
                    )
                    if (
                        distance > 0.65
                        and abs(vision.v) < 0.50
                        and abs(self.raw_relative_deg) < static_minimum
                    ):
                        self.raw_relative_deg = direction * static_minimum
                    self.raw_relative_deg = max(
                        -p.terminal_motor_limit_deg,
                        min(p.terminal_motor_limit_deg, self.raw_relative_deg),
                    )
                else:
                    if self.phase == "plus":
                        vmax = p.vmax_plus
                        brake_accel = p.brake_accel_plus
                    else:
                        vmax = p.vmax_minus
                        brake_accel = p.brake_accel_minus
                    stopping_distance = max(0.0, distance - p.stop_margin_cm)
                    v_stop = sqrt(2.0 * brake_accel * stopping_distance)
                    v_reference = direction * min(vmax, v_stop)
                    if self.phase == "plus" or distance > 2.5:
                        self.integral_deg *= 0.92

                    feedforward = direction * p.friction_feedforward_deg
                    self.raw_relative_deg = (
                        p.kv * (v_reference - vision.v)
                        + p.kp * error
                        + feedforward
                        + self.integral_deg
                    )
                    if (
                        distance > p.static_error_cm
                        and abs(vision.v) < p.static_speed_cmps
                        and abs(self.raw_relative_deg) < static_minimum
                    ):
                        self.raw_relative_deg = direction * static_minimum
            self.raw_relative_deg = max(
                -p.relative_motor_limit_deg,
                min(p.relative_motor_limit_deg, self.raw_relative_deg),
            )

        maximum_step = p.slew_deg_per_second * CONTROL_PERIOD_S
        delta = self.raw_relative_deg - self.ramped_relative_deg
        delta = max(-maximum_step, min(maximum_step, delta))
        self.ramped_relative_deg += delta
        return self.ramped_relative_deg


class H09Controller:
    """Preserved H09 2.0/1.6 window-PD law, adapted to calibrated level.

    This is included only as a qualitative model check.  It does not change
    the H09 source tree and is not the new candidate controller.
    """

    def __init__(self, _unused: ControllerParams) -> None:
        self.phase = "plus"
        self.plus_qualifier_s: Optional[float] = None
        self.final_qualifier_s: Optional[float] = None
        self.plus_time_s: Optional[float] = None
        self.finish_time_s: Optional[float] = None
        self.integral_deg = 0.0
        self.ramped_relative_deg = 0.0
        self.raw_relative_deg = 0.0
        self.last_valid_measurement_s = 0.0

    def update(self, now_s: float, vision: VisionFilter) -> float:
        if vision.ready and vision.valid_streak > 0:
            self.last_valid_measurement_s = vision.last_timestamp_s
        fresh = (
            vision.ready
            and vision.valid_streak >= 3
            and now_s - self.last_valid_measurement_s <= 0.150
        )
        if not fresh:
            self.raw_relative_deg = 0.0
        else:
            target = 5.0 if self.phase == "plus" else -5.0
            error = target - vision.x
            inside = abs(error) <= 0.60 and abs(vision.v) <= 2.50
            if self.phase == "plus":
                if inside:
                    if self.plus_qualifier_s is None:
                        self.plus_qualifier_s = now_s
                    elif now_s - self.plus_qualifier_s >= 0.080:
                        self.phase = "minus"
                        self.plus_time_s = now_s
                        self.plus_qualifier_s = None
                        target = -5.0
                        error = target - vision.x
                else:
                    self.plus_qualifier_s = None
            elif self.phase == "minus":
                if inside:
                    if self.final_qualifier_s is None:
                        self.final_qualifier_s = now_s
                    elif now_s - self.final_qualifier_s >= 0.300:
                        self.phase = "done"
                        self.finish_time_s = now_s
                else:
                    self.final_qualifier_s = None

            self.raw_relative_deg = 2.0 * error - 1.6 * vision.v
            if (
                abs(error) > 0.80
                and abs(vision.v) < 0.60
                and abs(self.raw_relative_deg) < 4.0
            ):
                self.raw_relative_deg = copysign(4.0, error)
            self.raw_relative_deg = max(-10.0, min(10.0, self.raw_relative_deg))

        maximum_step = 160.0 * CONTROL_PERIOD_S
        delta = self.raw_relative_deg - self.ramped_relative_deg
        self.ramped_relative_deg += max(-maximum_step, min(maximum_step, delta))
        return self.ramped_relative_deg


def sample_plant(rng: Random, severity: float = 1.0) -> PlantParams:
    """Sample a plausible plant; severity=1 is the design envelope."""

    def uniform(center: float, half_range: float) -> float:
        return center + rng.uniform(-half_range, half_range) * severity

    return PlantParams(
        # Geometry predicts 1.81.  The telemetry-derived crude fits span a
        # lower range because they include friction, so use 0.73--1.43.
        accel_gain=max(0.60, uniform(1.08, 0.35)),
        viscous_damping=max(0.10, uniform(0.34, 0.18)),
        dynamic_friction_deg=max(0.15, uniform(0.58, 0.25)),
        # H10T1J hardware tuning found about +6.0/-3.75 degrees at its hard
        # spots.  Base plus the local hump below brackets those observations
        # without counting the same stiction twice.
        breakaway_positive_deg=max(3.5, uniform(4.95, 0.70)),
        breakaway_negative_deg=max(2.4, uniform(3.30, 0.55)),
        local_stiction_extra_deg=max(0.0, uniform(0.45, 0.45)),
        level_error_deg=uniform(0.0, 0.25),
        track_bias_deg=uniform(0.0, 0.20),
        track_wave_deg=max(0.0, uniform(0.20, 0.15)),
        track_wave_phase=rng.uniform(-pi, pi),
        actuator_tau_s=max(0.035, uniform(0.070, 0.030)),
        command_delay_s=max(0.030, uniform(0.070, 0.025)),
        linkage_backlash_deg=max(0.0, uniform(0.25, 0.15)),
        vision_latency_s=max(0.015, uniform(0.035, 0.015)),
        vision_noise_cm=max(0.005, uniform(0.035, 0.020)),
        vision_scale=uniform(1.0, 0.015),
        vision_offset_cm=uniform(0.0, 0.08),
        # Armed H10T1J evidence contained no drops.  Keep a small non-zero
        # stress probability, but do not invent persistent vision failures.
        drop_probability=max(0.0, uniform(0.0005, 0.0005)),
    )


def _breakaway_threshold(plant: PlantParams, x_cm: float, direction: float) -> float:
    base = (
        plant.breakaway_positive_deg
        if direction >= 0.0
        else plant.breakaway_negative_deg
    )
    # The real COM7 trials showed isolated difficult spots rather than one
    # universal dead-zone.  Include broad humps at both official targets.
    d_plus = (x_cm - 5.0) / 1.15
    d_minus = (x_cm + 5.0) / 1.15
    local = plant.local_stiction_extra_deg * (
        1.0 / (1.0 + d_plus * d_plus) + 1.0 / (1.0 + d_minus * d_minus)
    )
    return base + local


def simulate(
    controller_params: ControllerParams,
    plant: PlantParams,
    seed: int = 1,
    duration_s: float = 5.2,
    dt_s: float = 0.005,
    record: bool = False,
    controller_class=ProfileController,
) -> TrialResult:
    rng = Random(seed)
    controller = controller_class(controller_params)
    vision = VisionFilter()

    x = 0.0
    v = 0.0
    true_level = LEVEL_COMMAND_DEG + plant.level_error_deg
    motor_abs = LEVEL_COMMAND_DEG
    sent_abs = LEVEL_COMMAND_DEG
    linkage_tilt = motor_abs - true_level
    last_linkage_direction = 0.0
    command_queue: List[Tuple[float, float]] = []
    vision_queue: List[Tuple[float, float, Optional[float]]] = []
    next_control_s = 0.0
    next_command_s = 0.0
    next_vision_s = 0.0
    maximum_x = x
    minimum_x = x
    maximum_abs_motor = abs(motor_abs)
    trace: Optional[Dict[str, List[float]]] = None
    if record:
        trace = {name: [] for name in (
            "time_s", "x_cm", "v_cmps", "vision_x_cm", "vision_v_cmps",
            "vision_v_long_cmps",
            "relative_command_deg", "motor_abs_deg", "linkage_tilt_deg",
            "phase_code",
        )}

    steps = int(duration_s / dt_s) + 1
    for step in range(steps):
        now_s = step * dt_s

        if now_s + 1e-9 >= next_vision_s:
            sampled_at = next_vision_s
            dropped = rng.random() < plant.drop_probability
            measured: Optional[float]
            if dropped:
                measured = None
            else:
                measured = (
                    plant.vision_scale * x
                    + plant.vision_offset_cm
                    + rng.gauss(0.0, plant.vision_noise_cm)
                )
                measured = round(measured * 100.0) / 100.0
            vision_queue.append(
                (sampled_at + plant.vision_latency_s, sampled_at, measured)
            )
            jitter = rng.uniform(-0.0012, 0.0012)
            next_vision_s += max(0.012, VISION_PERIOD_S + jitter)

        while vision_queue and vision_queue[0][0] <= now_s + 1e-9:
            _, sampled_at, measured = vision_queue.pop(0)
            vision.update(measured, sampled_at)

        if now_s + 1e-9 >= next_control_s:
            controller.update(now_s, vision)
            next_control_s += CONTROL_PERIOD_S

        if now_s + 1e-9 >= next_command_s:
            sent_abs = LEVEL_COMMAND_DEG + controller.ramped_relative_deg
            sent_abs = max(
                -ABSOLUTE_MOTOR_LIMIT_DEG,
                min(ABSOLUTE_MOTOR_LIMIT_DEG, sent_abs),
            )
            command_queue.append((now_s + plant.command_delay_s, sent_abs))
            next_command_s += COMMAND_PERIOD_S

        while command_queue and command_queue[0][0] <= now_s + 1e-9:
            _, sent_abs = command_queue.pop(0)

        motor_abs += (sent_abs - motor_abs) * min(1.0, dt_s / plant.actuator_tau_s)
        desired_linkage_tilt = motor_abs - true_level
        change = desired_linkage_tilt - linkage_tilt
        direction = 1.0 if change > 0.0 else (-1.0 if change < 0.0 else 0.0)
        if direction != 0.0 and direction != last_linkage_direction:
            last_linkage_direction = direction
        if abs(change) > plant.linkage_backlash_deg:
            linkage_tilt += change - copysign(plant.linkage_backlash_deg, change)

        track_tilt = (
            plant.track_bias_deg
            + plant.track_wave_deg
            * sin((2.0 * pi / 8.5) * x + plant.track_wave_phase)
        )
        effective_tilt = linkage_tilt + track_tilt
        force_direction = 1.0 if effective_tilt >= 0.0 else -1.0
        breakaway = _breakaway_threshold(plant, x, force_direction)
        if abs(v) < 0.045 and abs(effective_tilt) < breakaway:
            v = 0.0
            acceleration = 0.0
        else:
            friction_direction = (
                1.0 if v > 0.025 else (-1.0 if v < -0.025 else force_direction)
            )
            drive_tilt = (
                effective_tilt
                - plant.dynamic_friction_deg * friction_direction
            )
            acceleration = (
                plant.accel_gain * drive_tilt
                - plant.viscous_damping * v
            )
            v += acceleration * dt_s
        x += v * dt_s

        maximum_x = max(maximum_x, x)
        minimum_x = min(minimum_x, x)
        maximum_abs_motor = max(maximum_abs_motor, abs(motor_abs))

        if trace is not None:
            trace["time_s"].append(now_s)
            trace["x_cm"].append(x)
            trace["v_cmps"].append(v)
            trace["vision_x_cm"].append(vision.x if vision.ready else 0.0)
            trace["vision_v_cmps"].append(vision.v if vision.ready else 0.0)
            trace["vision_v_long_cmps"].append(
                vision.v_long if vision.ready else 0.0
            )
            trace["relative_command_deg"].append(controller.ramped_relative_deg)
            trace["motor_abs_deg"].append(motor_abs)
            trace["linkage_tilt_deg"].append(linkage_tilt)
            trace["phase_code"].append(
                0.0 if controller.phase == "plus" else (
                    1.0 if controller.phase == "minus" else 2.0
                )
            )

        if abs(x) >= 10.0:
            return TrialResult(
                False, "edge", controller.plus_time_s, controller.finish_time_s,
                maximum_x, minimum_x, x, v, maximum_abs_motor,
                controller.phase, trace,
            )

    finish = controller.finish_time_s
    actual_plus_ok = maximum_x >= 4.0 and maximum_x <= 6.15
    final_actual_ok = abs(x + 5.0) <= 1.0 and abs(v) <= 0.85
    success = (
        finish is not None
        and finish <= 5.0
        and actual_plus_ok
        and final_actual_ok
        and minimum_x >= -6.15
    )
    if success:
        reason = "pass"
    elif controller.plus_time_s is None:
        reason = "plus_not_qualified"
    elif finish is None:
        reason = "minus_not_settled"
    elif finish > 5.0:
        reason = "late"
    elif not actual_plus_ok:
        reason = "plus_actual_error"
    elif not final_actual_ok:
        reason = "final_actual_error"
    else:
        reason = "minus_overshoot"
    return TrialResult(
        success, reason, controller.plus_time_s, finish, maximum_x, minimum_x,
        x, v, maximum_abs_motor, controller.phase, trace,
    )


def simulate_h09(
    plant: PlantParams,
    seed: int = 1,
    duration_s: float = 5.2,
    record: bool = False,
) -> TrialResult:
    return simulate(
        ControllerParams(), plant, seed=seed, duration_s=duration_s,
        record=record, controller_class=H09Controller,
    )


def controller_from_vector(values: List[float]) -> ControllerParams:
    return ControllerParams(
        kp=values[0],
        kv=values[1],
        vmax_plus=values[2],
        vmax_minus=values[3],
        brake_accel_plus=values[4],
        brake_accel_minus=values[5],
        stop_margin_cm=values[6],
        friction_feedforward_deg=values[7],
        static_min_positive_deg=values[8],
        static_min_negative_deg=values[9],
        integral_gain=values[10],
        integral_limit_deg=values[11],
        terminal_distance_cm=values[12],
        terminal_motor_limit_deg=values[13],
        final_window_cm=values[14],
        final_speed_cmps=values[15],
    )


def result_cost(result: TrialResult) -> float:
    """Continuous penalty used during robust parameter search."""
    cost = 0.0
    if result.plus_time_s is None:
        cost += 35.0 + 5.0 * max(0.0, 4.0 - result.maximum_x_cm)
    else:
        cost += result.plus_time_s
    if result.finish_time_s is None:
        cost += 45.0 + 7.0 * abs(result.final_x_cm + 5.0)
        cost += 2.0 * abs(result.final_v_cmps)
    else:
        cost += 2.0 * result.finish_time_s
        cost += 80.0 * max(0.0, result.finish_time_s - 5.0)
    cost += 45.0 * max(0.0, result.maximum_x_cm - 6.0) ** 2
    cost += 45.0 * max(0.0, -6.0 - result.minimum_x_cm) ** 2
    cost += 20.0 * max(0.0, 4.0 - result.maximum_x_cm) ** 2
    cost += 22.0 * max(0.0, abs(result.final_x_cm + 5.0) - 0.70) ** 2
    if result.reason == "edge":
        cost += 500.0
    if not result.success:
        cost += 80.0
    return cost


if __name__ == "__main__":
    nominal = simulate(ControllerParams(), PlantParams(), seed=1, record=False)
    print(nominal.summary())
    print(
        "geometry_gain=",
        round(GEOMETRY_ACCEL_GAIN_CMPS2_PER_MOTOR_DEG, 4),
        "cm/s^2 per motor degree",
    )
