# Open-source Adoption Review

Reviewed: 2026-07-29.

## Adopted for K230-H01

Read-only local CanMV sources:

- `resources/examples/02-Media/rtsp_server.py`
- `resources/examples/02-Media/video_encoder.py`
- `resources/examples/14-Socket/network_wlan_ap.py`
- `resources/libs/WBCRtsp.py`

Adopted ideas:

- camera-to-H.264-encoder binding;
- RTSP session lifecycle;
- physical-address stream sending when the firmware supports it;
- K230 WLAN access-point configuration;
- bounded bit rate and GOP/frame-rate parameters.

The read-only source files are not modified. K230-H01 is a separate,
competition-specific candidate with indefinite runtime, clearer configuration,
fallback stream sending, and deterministic cleanup.

## Reviewed but not copied into K230-H01

`shared/open_source_candidates/upstream/2025_E_Challenge/` is an MIT-licensed
snapshot pinned to commit `52c5652502b07c426a81dc64b83b8b817ab10d08`.

- All five recorded SHA-256 values match `SHA256SUMS.txt`.
- All three Python files pass host-side `compile()`.
- `take_photo.py`: camera setup and SD-card collection ideas are useful for a
  later steel-ball dataset tool. It currently calls `Display.init()` twice with
  different outputs and has no outer resource-cleanup block, so it must not be
  copied unchanged into the H project.
- `2025E_ColorBlockTracking.py`: not relevant to pure image transmission;
  laboratory LAB thresholds, GPIO mappings, and its binary coordinate frame
  must not be reused without hardware adaptation.
- `2025E_Rectangle_Detection.py`: targets a 2025 E rectangular target and uses
  an incompatible binary UART frame. Its fallback repeatedly transmits the last
  valid coordinates, which is unsafe for a later H closed loop unless replaced
  by an explicit lost/stale state.

## Deferred

The existing steel-ball YOLO artifacts are not placed in the RTSP candidate.
Detection will be evaluated only after the unprocessed video link is physically
stable, because inference overlays and extra camera channels can change latency
and memory use.
