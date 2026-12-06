"""JY61 acceleration-feedforward simulator for 2026 H task 6.

This is an independent simulation candidate.  It does not modify the frozen
H10T1J, H11, or H08O candidates and it does not claim that the saved STM32
project contains the car line-following/A-point state machine.

The ball controller latches one arbitrary target and holds it for an entire
clockwise lap.  The plant reuses the uncertainty envelope developed for H11.
Unlike the older task6 model, the feedforward estimate is not allowed to see a
wheel command or future disturbance.  It comes from a delayed, quantised,
noisy JY61 acceleration stream with a one-second stationary bias calibration.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from math import copysign, exp, pi, sin
from random import Random
from typing import Dict, List, Optional, Tuple


LEVEL_COMMAND_DEG = -3.25
ABSOLUTE_MOTOR_LIMIT_DEG = 14.0
CONTROL_PERIOD_S = 0.020
COMMAND_PERIOD_S = 0.050
VISION_PERIOD_S = 1.0 / 57.0
PIPE_LIMIT_CM = 12.5
SCORING_ERROR_LIMIT_CM = 1.0


@dataclass(frozen=True)
class PlantParams:
    accel_gain: float = 1.08
    viscous_damping: float = 0.34
    dynamic_friction_deg: float = 0.58
    breakaway_positive_deg: float = 4.95
    breakaway_negative_deg: float = 3.30
    local_stiction_extra_deg: float = 0.45
    level_error_deg: float = 0.0
    track_bias_deg: float = 0.0
    track_wave_deg: float = 0.20
    track_wave_phase: float = 0.0
    actuator_tau_s: float = 0.070
    command_delay_s: float = 0.070
    # The STM32 control calculation remains at 20 ms.  This is the interval
    # between *accepted new absolute-position* motor commands; it is varied
    # per scenario for cadence studies without changing historic 50 ms runs.
    command_period_s: float = COMMAND_PERIOD_S
    linkage_backlash_deg: float = 0.25
    vision_latency_s: float = 0.035
    vision_noise_cm: float = 0.035
    vision_scale: float = 1.0
    vision_offset_cm: float = 0.0
    drop_probability: float = 0.0005


@dataclass(frozen=True)
class DriveParams:
    lap_time_s: float = 26.0
    centripetal_accel_cmps2: float = 2.0
    centripetal_sign: float = 1.0
    start_ramp_s: float = 1.0
    stop_ramp_s: float = 1.0
    ripple_accel_cmps2: float = 0.70
    ripple_frequency_hz: float = 0.90
    ripple_phase: float = 0.0
    second_ripple_ratio: float = 0.35
    shock_times_s: Tuple[float, ...] = ()
    shock_amplitudes_cmps2: Tuple[float, ...] = ()
    shock_widths_s: Tuple[float, ...] = ()
    imu_scale: float = 1.0
    imu_latency_s: float = 0.012
    imu_sample_period_s: float = 0.010
    imu_bias_cmps2: float = 0.0
    imu_noise_std_cmps2: float = 0.55
    imu_quantisation_cmps2: float = 0.48
    imu_vibration_cmps2: float = 0.60
    imu_vibration_frequency_hz: float = 13.0
    imu_vibration_phase: float = 0.0
    imu_drift_cmps2: float = 0.15
    imu_drift_frequency_hz: float = 0.18
    imu_drift_phase: float = 0.0
    imu_drop_probability: float = 0.002


@dataclass(frozen=True)
class InitialCondition:
    desired_target_cm: float = 0.0
    controller_target_error_cm: float = 0.0
    placement_error_cm: float = 0.0
    initial_velocity_cmps: float = 0.0
    prehold_s: float = 1.0


@dataclass(frozen=True)
class ControllerParams:
    kp: float = 2.0
    kd: float = 1.6
    ki: float = 0.8
    integral_limit_deg: float = 2.5
    integral_leak_per_s: float = 0.015
    static_min_positive_deg: float = 6.0
    static_min_negative_deg: float = 3.75
    static_error_cm: float = 0.45
    static_speed_cmps: float = 0.65
    quiet_error_cm: float = 0.08
    relative_motor_limit_deg: float = 10.0
    slew_deg_per_second: float = 160.0
    velocity_filter_alpha: float = 0.40
    imu_feedforward_deg_per_cmps2: float = 0.0
    imu_feedforward_limit_deg: float = 0.0
    imu_deadband_cmps2: float = 0.50
    imu_filter_alpha: float = 0.30
    imu_fresh_timeout_s: float = 0.100


@dataclass
class TrialResult:
    success: bool
    reason: str
    lap_time_s: float
    desired_target_cm: float
    controller_target_cm: float
    maximum_abs_error_cm: float
    rms_error_cm: float
    final_error_cm: float
    maximum_x_cm: float
    minimum_x_cm: float
    maximum_abs_relative_command_deg: float
    maximum_abs_feedforward_deg: float
    first_violation_time_s: Optional[float]
    trace: Optional[Dict[str, List[float]]] = None

    def summary(self) -> Dict[str, object]:
        data = asdict(self)
        data.pop("trace", None)
        return data


class VisionFilter:
    """Firmware-shaped 57 Hz position and 45--85 ms velocity filter."""

    def __init__(self, velocity_alpha: float) -> None:
        self.velocity_alpha = velocity_alpha
        self.ready = False
        self.x = 0.0
        self.v = 0.0
        self.last_timestamp_s = -1.0e9
        self.last_received_s = -1.0e9
        self.history: List[Tuple[float, float]] = []
        self.valid_streak = 0

    def update(
        self,
        measured_x: Optional[float],
        sampled_at_s: float,
        received_at_s: float,
    ) -> None:
        if measured_x is None:
            self.valid_streak = 0
            return
        self.valid_streak = min(255, self.valid_streak + 1)
        self.last_received_s = received_at_s
        if (
            not self.ready
            or sampled_at_s <= self.last_timestamp_s
            or sampled_at_s - self.last_timestamp_s > 0.150
        ):
            self.ready = True
            self.x = measured_x
            self.v = 0.0
            self.last_timestamp_s = sampled_at_s
            self.history = [(sampled_at_s, measured_x)]
            return

        self.x += 0.65 * (measured_x - self.x)
        candidates = []
        for old_t, old_x in self.history:
            age = sampled_at_s - old_t
            if 0.045 <= age <= 0.085:
                candidates.append((abs(age - 0.060), age, old_x))
        if candidates:
            _, age, old_x = min(candidates)
            raw_v = max(-40.0, min(40.0, (measured_x - old_x) / age))
            self.v += self.velocity_alpha * (raw_v - self.v)

        self.history.append((sampled_at_s, measured_x))
        self.history = self.history[-10:]
        self.last_timestamp_s = sampled_at_s


class JY61Filter:
    """Firmware-shaped stationary calibration and longitudinal filtering."""

    def __init__(
        self,
        alpha: float,
        deadband_cmps2: float,
        fresh_timeout_s: float,
    ) -> None:
        self.alpha = alpha
        self.deadband_cmps2 = deadband_cmps2
        self.fresh_timeout_s = fresh_timeout_s
        self.bias_sum = 0.0
        self.bias_count = 0
        self.bias_cmps2 = 0.0
        self.bias_ready = False
        self.filtered_cmps2 = 0.0
        self.latest_raw_cmps2 = 0.0
        self.last_received_s = -1.0e9

    def update(
        self,
        measured_cmps2: float,
        sampled_at_s: float,
        received_at_s: float,
    ) -> None:
        self.last_received_s = received_at_s
        self.latest_raw_cmps2 = measured_cmps2
        if sampled_at_s < 0.0:
            self.bias_sum += measured_cmps2
            self.bias_count += 1
            self.bias_cmps2 = self.bias_sum / self.bias_count
            self.bias_ready = self.bias_count >= 10
            self.filtered_cmps2 = 0.0
            return
        if not self.bias_ready:
            return
        linear = measured_cmps2 - self.bias_cmps2
        if abs(linear) <= self.deadband_cmps2:
            linear = 0.0
        else:
            linear = copysign(
                abs(linear) - self.deadband_cmps2,
                linear,
            )
        self.filtered_cmps2 += self.alpha * (
            linear - self.filtered_cmps2
        )

    def fresh_value(self, now_s: float) -> Optional[float]:
        if (
            not self.bias_ready
            or now_s - self.last_received_s > self.fresh_timeout_s
        ):
            return None
        return self.filtered_cmps2


class HoldController:
    """One-target hold controller; there is deliberately no task-3 sequence."""

    def __init__(self, params: ControllerParams, target_cm: float) -> None:
        self.p = params
        self.target_cm = target_cm
        self.integral_deg = 0.0
        self.raw_relative_deg = 0.0
        self.ramped_relative_deg = 0.0
        self.feedforward_deg = 0.0

    @staticmethod
    def _sign(value: float) -> float:
        return 1.0 if value > 0.0 else (-1.0 if value < 0.0 else 0.0)

    def update(
        self,
        now_s: float,
        vision: VisionFilter,
        measured_drive_accel_cmps2: Optional[float] = None,
    ) -> float:
        fresh = (
            vision.ready
            and vision.valid_streak >= 3
            and now_s - vision.last_received_s <= 0.150
        )
        if not fresh:
            # Safety behavior matches the project rule: stale vision removes
            # active correction and returns toward the calibrated level.
            self.raw_relative_deg = 0.0
            self.integral_deg *= max(
                0.0, 1.0 - 2.0 * CONTROL_PERIOD_S
            )
            self.feedforward_deg = 0.0
        else:
            error = self.target_cm - vision.x
            if abs(error) <= self.p.quiet_error_cm and abs(vision.v) < 0.25:
                # Retain learned tilt bias but avoid integrating camera noise.
                self.integral_deg *= max(
                    0.0,
                    1.0 - self.p.integral_leak_per_s * CONTROL_PERIOD_S,
                )
            else:
                self.integral_deg += self.p.ki * error * CONTROL_PERIOD_S
                self.integral_deg = max(
                    -self.p.integral_limit_deg,
                    min(self.p.integral_limit_deg, self.integral_deg),
                )

            feedforward = 0.0
            if measured_drive_accel_cmps2 is not None:
                feedforward = (
                    self.p.imu_feedforward_deg_per_cmps2
                    * measured_drive_accel_cmps2
                )
                feedforward = max(
                    -self.p.imu_feedforward_limit_deg,
                    min(self.p.imu_feedforward_limit_deg, feedforward),
                )
            self.feedforward_deg = feedforward
            self.raw_relative_deg = (
                self.p.kp * error
                - self.p.kd * vision.v
                + self.integral_deg
                - feedforward
            )
            direction = self._sign(error)
            static_minimum = (
                self.p.static_min_positive_deg
                if direction >= 0.0
                else self.p.static_min_negative_deg
            )
            if (
                abs(error) > self.p.static_error_cm
                and abs(vision.v) < self.p.static_speed_cmps
                and abs(self.raw_relative_deg) < static_minimum
            ):
                self.raw_relative_deg = direction * static_minimum

            self.raw_relative_deg = max(
                -self.p.relative_motor_limit_deg,
                min(self.p.relative_motor_limit_deg, self.raw_relative_deg),
            )

        maximum_step = self.p.slew_deg_per_second * CONTROL_PERIOD_S
        delta = self.raw_relative_deg - self.ramped_relative_deg
        self.ramped_relative_deg += max(-maximum_step, min(maximum_step, delta))
        return self.ramped_relative_deg


def sample_plant(
    rng: Random,
    severity: float = 1.0,
    calibrated_level: bool = True,
) -> PlantParams:
    def uniform(center: float, half_range: float) -> float:
        return center + rng.uniform(-half_range, half_range) * severity

    level_half_range = 0.18 if calibrated_level else 0.80
    return PlantParams(
        accel_gain=max(0.60, uniform(1.08, 0.35)),
        viscous_damping=max(0.10, uniform(0.34, 0.18)),
        dynamic_friction_deg=max(0.15, uniform(0.58, 0.25)),
        breakaway_positive_deg=max(3.5, uniform(4.95, 0.70)),
        breakaway_negative_deg=max(2.4, uniform(3.30, 0.55)),
        local_stiction_extra_deg=max(0.0, uniform(0.45, 0.45)),
        level_error_deg=uniform(0.0, level_half_range),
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
        drop_probability=max(0.0, uniform(0.0005, 0.0005)),
    )


def sample_drive(rng: Random, severity: float = 1.0) -> DriveParams:
    lap_time = rng.uniform(23.5, 29.2)
    shock_count = rng.randint(5, 10)
    shock_times = tuple(
        sorted(rng.uniform(1.0, lap_time - 0.8) for _ in range(shock_count))
    )
    shock_amplitudes = tuple(
        rng.uniform(-1.0, 1.0) * rng.uniform(2.0, 6.0) * severity
        for _ in range(shock_count)
    )
    shock_widths = tuple(rng.uniform(0.055, 0.16) for _ in range(shock_count))
    return DriveParams(
        lap_time_s=lap_time,
        centripetal_accel_cmps2=rng.uniform(0.8, 3.2) * severity,
        centripetal_sign=-1.0 if rng.random() < 0.5 else 1.0,
        start_ramp_s=rng.uniform(0.55, 1.25),
        stop_ramp_s=rng.uniform(0.55, 1.25),
        ripple_accel_cmps2=rng.uniform(0.25, 1.25) * severity,
        ripple_frequency_hz=rng.uniform(0.55, 1.45),
        ripple_phase=rng.uniform(-pi, pi),
        second_ripple_ratio=rng.uniform(0.15, 0.50),
        shock_times_s=shock_times,
        shock_amplitudes_cmps2=shock_amplitudes,
        shock_widths_s=shock_widths,
        imu_scale=rng.uniform(0.90, 1.10),
        imu_latency_s=rng.uniform(0.006, 0.025),
        imu_sample_period_s=rng.uniform(0.008, 0.020),
        imu_bias_cmps2=rng.uniform(-1.5, 1.5),
        imu_noise_std_cmps2=rng.uniform(0.25, 0.90),
        imu_quantisation_cmps2=0.48,
        imu_vibration_cmps2=rng.uniform(0.15, 1.20),
        imu_vibration_frequency_hz=rng.uniform(8.0, 28.0),
        imu_vibration_phase=rng.uniform(-pi, pi),
        imu_drift_cmps2=rng.uniform(0.05, 0.35),
        imu_drift_frequency_hz=rng.uniform(0.08, 0.30),
        imu_drift_phase=rng.uniform(-pi, pi),
        imu_drop_probability=rng.uniform(0.0, 0.015),
    )


def sample_initial(
    rng: Random,
    target_limit_cm: float = 8.0,
    prehold_s: float = 1.0,
) -> InitialCondition:
    return InitialCondition(
        desired_target_cm=rng.uniform(-target_limit_cm, target_limit_cm),
        # A short multi-frame latch should be considerably better than one
        # noisy frame; systematic calibration error remains in the plant.
        controller_target_error_cm=rng.uniform(-0.06, 0.06),
        placement_error_cm=rng.uniform(-0.12, 0.12),
        initial_velocity_cmps=rng.uniform(-0.12, 0.12),
        prehold_s=prehold_s,
    )


def drive_acceleration(drive: DriveParams, drive_time_s: float) -> float:
    if drive_time_s < 0.0 or drive_time_s > drive.lap_time_s:
        return 0.0
    ramp_up = min(1.0, drive_time_s / drive.start_ramp_s)
    ramp_down = min(1.0, (drive.lap_time_s - drive_time_s) / drive.stop_ramp_s)
    envelope = max(0.0, min(ramp_up, ramp_down))
    phase = 2.0 * pi * drive.ripple_frequency_hz * drive_time_s
    acceleration = drive.centripetal_sign * envelope * (
        drive.centripetal_accel_cmps2
        + drive.ripple_accel_cmps2 * sin(phase + drive.ripple_phase)
        + drive.second_ripple_ratio
        * drive.ripple_accel_cmps2
        * sin(2.13 * phase - 0.4 * drive.ripple_phase)
    )
    for center, amplitude, width in zip(
        drive.shock_times_s,
        drive.shock_amplitudes_cmps2,
        drive.shock_widths_s,
    ):
        z = (drive_time_s - center) / width
        if abs(z) <= 4.0:
            acceleration += amplitude * exp(-0.5 * z * z)
    return acceleration


def jy61_measurement(
    drive: DriveParams,
    sampled_at_s: float,
    rng: Random,
) -> float:
    true_acceleration = drive_acceleration(drive, sampled_at_s)
    measured = (
        drive.imu_scale * true_acceleration
        + drive.imu_bias_cmps2
        + rng.gauss(0.0, drive.imu_noise_std_cmps2)
        + drive.imu_vibration_cmps2
        * sin(
            2.0 * pi * drive.imu_vibration_frequency_hz * sampled_at_s
            + drive.imu_vibration_phase
        )
        + drive.imu_drift_cmps2
        * sin(
            2.0 * pi * drive.imu_drift_frequency_hz * sampled_at_s
            + drive.imu_drift_phase
        )
    )
    quantum = drive.imu_quantisation_cmps2
    if quantum > 0.0:
        measured = round(measured / quantum) * quantum
    return measured


def _breakaway_threshold(plant: PlantParams, x_cm: float, direction: float) -> float:
    base = (
        plant.breakaway_positive_deg
        if direction >= 0.0
        else plant.breakaway_negative_deg
    )
    # Retain the two empirically difficult areas seen during earlier tuning,
    # plus a weak general position wave for arbitrary task-6 targets.
    d_plus = (x_cm - 5.0) / 1.15
    d_minus = (x_cm + 5.0) / 1.15
    local = plant.local_stiction_extra_deg * (
        1.0 / (1.0 + d_plus * d_plus)
        + 1.0 / (1.0 + d_minus * d_minus)
    )
    return base + local


def simulate(
    controller_params: ControllerParams,
    plant: PlantParams,
    drive: DriveParams,
    initial: InitialCondition,
    seed: int = 1,
    dt_s: float = 0.010,
    record: bool = False,
) -> TrialResult:
    rng = Random(seed)
    controller_target = (
        initial.desired_target_cm + initial.controller_target_error_cm
    )
    controller = HoldController(controller_params, controller_target)
    vision = VisionFilter(controller_params.velocity_filter_alpha)
    imu = JY61Filter(
        controller_params.imu_filter_alpha,
        controller_params.imu_deadband_cmps2,
        controller_params.imu_fresh_timeout_s,
    )

    x = initial.desired_target_cm + initial.placement_error_cm
    v = initial.initial_velocity_cmps
    true_level = LEVEL_COMMAND_DEG + plant.level_error_deg
    motor_abs = LEVEL_COMMAND_DEG
    sent_abs = LEVEL_COMMAND_DEG
    linkage_tilt = motor_abs - true_level
    command_queue: List[Tuple[float, float]] = []
    vision_queue: List[Tuple[float, float, Optional[float]]] = []
    imu_queue: List[Tuple[float, float, float]] = []
    next_control_s = -initial.prehold_s
    next_command_s = -initial.prehold_s
    next_vision_s = -initial.prehold_s
    next_imu_s = -initial.prehold_s
    maximum_x = x
    minimum_x = x
    maximum_abs_error = 0.0
    squared_error_sum = 0.0
    scoring_samples = 0
    maximum_abs_relative_command = 0.0
    maximum_abs_feedforward = 0.0
    first_violation: Optional[float] = None

    trace: Optional[Dict[str, List[float]]] = None
    if record:
        trace = {name: [] for name in (
            "time_s", "x_cm", "desired_target_cm", "error_cm", "v_cmps",
            "vision_x_cm", "vision_v_cmps", "drive_accel_cmps2",
            "jy61_raw_accel_cmps2", "jy61_filtered_accel_cmps2",
            "feedforward_deg",
            "relative_command_deg", "motor_abs_deg", "linkage_tilt_deg",
        )}

    total_duration = initial.prehold_s + drive.lap_time_s
    steps = int(total_duration / dt_s) + 1
    for step in range(steps):
        now_s = -initial.prehold_s + step * dt_s
        drive_time = now_s

        if now_s + 1.0e-9 >= next_imu_s:
            sampled_at = next_imu_s
            if rng.random() >= drive.imu_drop_probability:
                measurement = jy61_measurement(drive, sampled_at, rng)
                imu_queue.append(
                    (
                        sampled_at + drive.imu_latency_s,
                        sampled_at,
                        measurement,
                    )
                )
            next_imu_s += drive.imu_sample_period_s

        while imu_queue and imu_queue[0][0] <= now_s + 1.0e-9:
            received_at, sampled_at, measured = imu_queue.pop(0)
            imu.update(measured, sampled_at, received_at)

        if now_s + 1.0e-9 >= next_vision_s:
            sampled_at = next_vision_s
            measured: Optional[float]
            if rng.random() < plant.drop_probability:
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
            next_vision_s += max(
                0.012, VISION_PERIOD_S + rng.uniform(-0.0012, 0.0012)
            )

        while vision_queue and vision_queue[0][0] <= now_s + 1.0e-9:
            received_at, sampled_at, measured = vision_queue.pop(0)
            vision.update(measured, sampled_at, received_at)

        if now_s + 1.0e-9 >= next_control_s:
            controller.update(
                now_s,
                vision,
                imu.fresh_value(now_s),
            )
            next_control_s += CONTROL_PERIOD_S

        if now_s + 1.0e-9 >= next_command_s:
            sent_abs = LEVEL_COMMAND_DEG + controller.ramped_relative_deg
            sent_abs = max(
                -ABSOLUTE_MOTOR_LIMIT_DEG,
                min(ABSOLUTE_MOTOR_LIMIT_DEG, sent_abs),
            )
            command_queue.append((now_s + plant.command_delay_s, sent_abs))
            next_command_s += plant.command_period_s

        while command_queue and command_queue[0][0] <= now_s + 1.0e-9:
            _, sent_abs = command_queue.pop(0)

        motor_abs += (sent_abs - motor_abs) * min(1.0, dt_s / plant.actuator_tau_s)
        desired_linkage_tilt = motor_abs - true_level
        change = desired_linkage_tilt - linkage_tilt
        if abs(change) > plant.linkage_backlash_deg:
            linkage_tilt += change - copysign(plant.linkage_backlash_deg, change)

        track_tilt = (
            plant.track_bias_deg
            + plant.track_wave_deg
            * sin((2.0 * pi / 8.5) * x + plant.track_wave_phase)
        )
        vehicle_accel = drive_acceleration(drive, drive_time)
        equivalent_tilt = (
            linkage_tilt + track_tilt + vehicle_accel / plant.accel_gain
        )
        force_direction = 1.0 if equivalent_tilt >= 0.0 else -1.0
        breakaway = _breakaway_threshold(plant, x, force_direction)
        if abs(v) < 0.045 and abs(equivalent_tilt) < breakaway:
            v = 0.0
        else:
            friction_direction = (
                1.0 if v > 0.025 else (
                    -1.0 if v < -0.025 else force_direction
                )
            )
            drive_tilt = (
                linkage_tilt
                + track_tilt
                - plant.dynamic_friction_deg * friction_direction
            )
            acceleration = (
                plant.accel_gain * drive_tilt
                + vehicle_accel
                - plant.viscous_damping * v
            )
            v += acceleration * dt_s
        x += v * dt_s

        maximum_x = max(maximum_x, x)
        minimum_x = min(minimum_x, x)
        maximum_abs_relative_command = max(
            maximum_abs_relative_command,
            abs(controller.ramped_relative_deg),
        )
        maximum_abs_feedforward = max(
            maximum_abs_feedforward,
            abs(controller.feedforward_deg),
        )

        if now_s >= -1.0e-9:
            error = x - initial.desired_target_cm
            abs_error = abs(error)
            maximum_abs_error = max(maximum_abs_error, abs_error)
            squared_error_sum += error * error
            scoring_samples += 1
            if abs_error >= SCORING_ERROR_LIMIT_CM and first_violation is None:
                first_violation = max(0.0, now_s)

            if trace is not None:
                trace["time_s"].append(max(0.0, now_s))
                trace["x_cm"].append(x)
                trace["desired_target_cm"].append(initial.desired_target_cm)
                trace["error_cm"].append(error)
                trace["v_cmps"].append(v)
                trace["vision_x_cm"].append(vision.x if vision.ready else 0.0)
                trace["vision_v_cmps"].append(vision.v if vision.ready else 0.0)
                trace["drive_accel_cmps2"].append(vehicle_accel)
                trace["jy61_raw_accel_cmps2"].append(
                    imu.latest_raw_cmps2
                )
                trace["jy61_filtered_accel_cmps2"].append(
                    imu.filtered_cmps2 if imu.bias_ready else 0.0
                )
                trace["feedforward_deg"].append(controller.feedforward_deg)
                trace["relative_command_deg"].append(
                    controller.ramped_relative_deg
                )
                trace["motor_abs_deg"].append(motor_abs)
                trace["linkage_tilt_deg"].append(linkage_tilt)

    final_error = x - initial.desired_target_cm
    rms_error = (
        (squared_error_sum / scoring_samples) ** 0.5
        if scoring_samples else float("inf")
    )
    time_ok = drive.lap_time_s <= 30.0
    position_ok = maximum_abs_error < SCORING_ERROR_LIMIT_CM
    edge_ok = maximum_x < PIPE_LIMIT_CM and minimum_x > -PIPE_LIMIT_CM
    success = time_ok and position_ok and edge_ok
    if success:
        reason = "pass"
    elif not time_ok:
        reason = "lap_overtime"
    elif not edge_ok:
        reason = "pipe_edge"
    else:
        reason = "error_limit"
    return TrialResult(
        success=success,
        reason=reason,
        lap_time_s=drive.lap_time_s,
        desired_target_cm=initial.desired_target_cm,
        controller_target_cm=controller_target,
        maximum_abs_error_cm=maximum_abs_error,
        rms_error_cm=rms_error,
        final_error_cm=final_error,
        maximum_x_cm=maximum_x,
        minimum_x_cm=minimum_x,
        maximum_abs_relative_command_deg=maximum_abs_relative_command,
        maximum_abs_feedforward_deg=maximum_abs_feedforward,
        first_violation_time_s=first_violation,
        trace=trace,
    )


def sample_scenario(
    rng: Random,
    target_limit_cm: float = 8.0,
    severity: float = 1.0,
    calibrated_level: bool = True,
    prehold_s: float = 1.0,
) -> Tuple[PlantParams, DriveParams, InitialCondition, int]:
    return (
        sample_plant(rng, severity, calibrated_level),
        sample_drive(rng, severity),
        sample_initial(rng, target_limit_cm, prehold_s),
        rng.randrange(1, 2**31 - 1),
    )


def controller_from_vector(values: List[float]) -> ControllerParams:
    return ControllerParams(
        kp=values[0],
        kd=values[1],
        ki=values[2],
        integral_limit_deg=values[3],
        static_min_positive_deg=values[4],
        static_min_negative_deg=values[5],
        static_error_cm=values[6],
        static_speed_cmps=values[7],
        quiet_error_cm=values[8],
        relative_motor_limit_deg=values[9],
        slew_deg_per_second=values[10],
        velocity_filter_alpha=values[11],
        imu_feedforward_deg_per_cmps2=(
            values[12] if len(values) > 12 else 0.0
        ),
        imu_feedforward_limit_deg=(values[13] if len(values) > 13 else 0.0),
        imu_deadband_cmps2=(values[14] if len(values) > 14 else 0.50),
    )


def result_cost(result: TrialResult) -> float:
    margin_penalty = max(0.0, result.maximum_abs_error_cm - 0.70)
    violation_penalty = max(
        0.0, result.maximum_abs_error_cm - SCORING_ERROR_LIMIT_CM
    )
    cost = (
        2.0 * result.rms_error_cm
        + 12.0 * result.maximum_abs_error_cm
        + 120.0 * margin_penalty * margin_penalty
        + 1200.0 * violation_penalty * violation_penalty
        + 0.015 * result.maximum_abs_relative_command_deg
    )
    if not result.success:
        cost += 180.0
    return cost


if __name__ == "__main__":
    nominal = simulate(
        ControllerParams(),
        PlantParams(),
        DriveParams(),
        InitialCondition(),
        record=False,
    )
    print(nominal.summary())
