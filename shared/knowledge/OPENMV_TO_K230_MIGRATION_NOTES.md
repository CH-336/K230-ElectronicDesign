# OpenMV ideas that transfer to CanMV K230

These are reusable ideas, not code to copy verbatim.

- Divide the image into several ROIs for line following instead of trusting one global blob.
- Use `find_blobs` thresholds as a first-stage candidate generator, then filter by area, aspect ratio, location and continuity.
- Tune thresholds on-site and display the current ROI, center and threshold result.
- For intersections, combine multiple ROI hits rather than making a decision from one pixel region.
- Use clear UART frame headers/terminators and explicit target-valid states.
- For digits, first locate a stable object/number region, then classify; collect multi-angle data.
- For aiming, combine target-center detection, laser-spot detection, smoothing and explicit error output.
- K230 should normally output target coordinates/errors; STM32 or a dedicated controller should generate PWM/PID.

Do not preserve large blocks of third-party tutorial code here. Re-implement concepts with CanMV K230 APIs and the current project protocol.
