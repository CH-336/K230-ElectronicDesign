# Recovered project context

## Priority order

1. Black guidance-line following / parking alignment assistance.
2. Parking-space digits 1-6.
3. Black A4 occupancy/empty-space recognition.
4. Two-axis gimbal enhancement.

## K230 outputs

Prefer simple UART fields such as:

- `error_x`
- `angle_error`
- intersection/parking-region state
- digit/space occupancy state

The chassis controller remains responsible for motion control.

## Gimbal decision

The original two ZDTX42 stepper idea was replaced with two 270-degree servos. K230 should not directly generate servo PWM because observed PWM spikes caused jitter. K230 sends angle/direction commands; STM32F103C8T6 or a dedicated servo controller generates stable PWM.

Initial yaw observations:

- 90 degrees: forward
- 135/180 degrees: left
- 45 degrees: right

These values were provisional and should not be treated as final mechanical calibration.

## Reusable algorithm ideas

- Five-point/multi-ROI line following.
- Threshold + blob filtering.
- Multi-frame stability for parking-space state.
- State machine: WAIT, LINE_TRACE, PARK_SEARCH, PARK_ALIGN, PARK_IN, STOP.
- Keep gimbal out of the chassis closed loop by default.
