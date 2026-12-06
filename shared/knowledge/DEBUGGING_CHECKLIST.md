# K230 + STM32 debugging checklist

## Vision first

- Freeze actuator motion.
- Verify target and laser/line separately.
- Check false positives under daylight, reflections and shadows.
- Confirm local ROI never escapes the physically valid region.
- Log/overlay FPS and errors.

## UART second

- Verify TX -> RX and common ground.
- Print parsed frames without moving actuators.
- Confirm positive/negative error directions.
- Confirm `$N#` stops control.

## Actuator third

- Test one axis at a time.
- Confirm direction constants.
- Measure smallest command that causes real motion.
- Add angle safety limits.
- Start with slow update periods.

## Closed loop last

- Start with a stationary target.
- Test large error, medium error, near-center behavior separately.
- Record a video and identify the exact frame where error changes sign.
- Change only one control mechanism per experiment.
