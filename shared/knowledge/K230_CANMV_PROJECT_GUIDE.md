# K230 / CanMV reusable project guide

## Recommended starting points

The uploaded CanMV archive is a complete firmware/source repository, not a single application. For competition projects, search in this order:

1. `shared/canmv_official/canmv_k230-canmv_k230/resources/examples/`
2. `shared/canmv_official/canmv_k230-canmv_k230/resources/libs/`
3. `shared/canmv_official/canmv_k230-canmv_k230/port/` only when an API wrapper or board detail must be understood.

For a new camera project, first locate examples for:

- Sensor initialization and snapshot
- Display output to IDE/LCD
- Manual exposure/gain when ambient light changes
- `find_blobs`, `find_rects`, `find_circles`
- UART + FPIOA pin mapping
- Model/KModel deployment if AI detection is needed

## Reusable architecture

A reliable K230 competition vision loop usually separates:

1. image acquisition;
2. target candidate generation;
3. geometric/color filtering;
4. historical continuity scoring;
5. multi-frame hold or loss confirmation;
6. filtered coordinates/errors;
7. UART output;
8. on-screen debug overlays.

Do not mix actuator PWM generation into K230 vision code when a separate STM32 can produce cleaner, safer control signals.
