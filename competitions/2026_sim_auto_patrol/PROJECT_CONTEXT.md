# Recovered project context

## Basic visual work

A cup detection model trained on the Canaan cloud platform detected white paper cups reliably.

Monocular ranging parameters used at 1280x720 AI input:

- `FX_PIXEL = 1000.0`
- `REAL_WIDTH_CM = 7.0`
- `CUP_RADIUS_CM = 3.5`
- `B_TO_LENS_FORWARD_CM = -6.7`
- `SMOOTH_ALPHA = 0.05`
- `MIN_SCORE = 0.65`

Reported B-point ranging error after mounting was about 1 cm.

## Digit recognition

A first 0-9 model had about 50 images per class and high validation mAP, but side views confused 2/9, 3/8, 0/8 and 8/6. About 500 additional multi-angle images were collected, and labels were enlarged to include the digit plus some cup background.

Suggested training setup at that time:

- K230, nncase 2.9.0
- epoch 150
- batch 8
- learning rate 0.001

## Traditional line/cross vision

A useful black threshold was:

`(7, 25, -10, 6, -4, 7)`

For C-to-D centering, stable `error_x` was more important than forcing a cross classification. When horizontal + vertical structure appeared, the vertical ROI center should dominate to avoid lower-left fragments pulling the center.

## Architecture decisions

- K230 outputs errors/states through UART.
- Ultrasonic sensors should lead obstacle avoidance; vision is auxiliary.
- Suggested modes included basic ranging, D-point ranging, digit recognition and avoidance.
- After the assessment, a gimbal was considered for future vision work.
