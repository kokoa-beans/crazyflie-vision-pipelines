# External iPhone positioning

DroidCam sends JPEGs from a fixed iPhone to the laptop over USB. The laptop estimates ArUco marker-center XYZ and orientation. The camera-only benches record images or pose estimates for review. The estimator bench has a separate propulsion-disabled radio mode for diagnostic XYZ packets.

[Print the 80 mm ArUco ID 1 tag (A4 PDF)](assets/webcam_marker_v1/aruco_id1_80mm_print.pdf) at **100% / Actual size**. Keep the white border, cut at the dotted 100 mm outline, and measure the printed black square. To regenerate it from this directory, run `/usr/bin/python3 -B tools/render_print_marker.py` with Matplotlib installed.

## Upward-facing ArUco height test

[Setup and commands](docs/camera_benches.md#upward-facing-aruco-height-test) for a continuous pose sweep with a downward-facing tag. The live preview shows position and angles, and the runner pairs periodic photos with rows in `pose_trace.csv`. The [fast detector's phone sweep](../docs/validation.md#fast-aruco-live-sweep--2026-12-03) produced about 19 screened XYZ updates per second, with a longest gap of 1.43 s.

Use the [continuous detector sweep](docs/camera_benches.md#compare-detector-modes-during-a-sweep) to compare tracking coverage and host processing time over the range you choose.

## Markerless iPhone pose bench

[Setup and commands](docs/camera_benches.md#markerless-iphone-pose-bench) for reviewing motor hubs in saved frames. Physical capture and labeling are pending.

## Estimator integration

Run the [propulsion-disabled estimator bench](docs/estimator_bench.md) for the upright-marker configuration. Two physical attempts stopped before sending positions. The alignment retry fix is software-tested and awaits a physical retest. The [medium-range issue](../docs/issues/001-medium-tracking.md) remains deferred.

The [latency bench](docs/estimator_bench.md#measure-camera-to-estimator-latency) times external positioning and the onboard estimate during a continuous vertical sweep. It supports the 40 mm underside tag.

The [propellers-off checks](docs/estimator_bench.md#propellers-off-hover-checks) show movement cues, the live camera, a tag orientation viewer, and radio status in one desktop window. The vertical position check waits for five seconds of steady XYZ, then compares camera and onboard height during one continuous hand-carried sweep. The [short hover demo](docs/estimator_bench.md#short-aruco-assisted-hover-demo) and its bench modes have software tests. Physical validation is pending.

## Data flow

```mermaid
flowchart LR
    A[Fixed iPhone / DroidCam] --> B[Source-bound USB MJPEG]
    B --> C[Newest JPEG slot]
    C --> D[ArUco corners + IPPE poses]
    D --> E[Separate XYZ / orientation screens]
    E --> F[Preview + raw / quality logs]
```

Coordinates are OpenCV camera coordinates in metres: **X image-right, Y image-down, Z forward**, origin at the camera and position at marker center. Camera Z measures depth along the lens axis. Room alignment and marker-to-drone transforms are pending.

## Source map

| Path | Purpose |
| --- | --- |
| `webcam_bench/usb.py`, `latest.py` | USB route validation, MJPEG capture, newest-frame buffer and timing |
| `webcam_bench/core.py` | Original marker detector |
| `webcam_bench/pose.py`, `pose_quality.py` | Calibration, raw IPPE poses, quality screens and rendering |
| `tools/aruco_height_test.py`, `tools/iphone_drone_pose_bench.py` | Measured-height capture and offline manual motor-hub pose review |
| `webcam_bench/corner_probe.py` | Experimental scale-aware corner refinement, explicit opt-in |
| `tools/distance_test.py` | User-run stationary close/medium/far captures |
| `tools/medium_displacement_test.py` | User-run medium A/B/A displacement and return captures |
| `tools/medium_motion_test.py` | Current user-run, unmeasured medium movement/loss check |
| `webcam_bench/extpos_bridge.py`, `tools/external_position_bench.py` | Quality/freshness-gated transform and explicit props-off estimator bench; offline replay by default |
| `webcam_bench/relative_preview.py`, `tools/preview_relative_controller.py` | Pure, logged-only correction policy and offline replay plot; no transport or aircraft API |
| `tools/review_latest_pose.py`, `compare_distance_test.py` | Offline original-image verification and capture comparison |
| `tools/review_medium_motion.py` | Five-clip motion review, hash/accounting/quality checks and privacy-filtered numerical export |
| `tools/validate_corner_probe.py` | Offline synthetic and saved-image detector comparisons |

## Environment and offline checks

The original validated host used system Python 3.12, OpenCV **4.6 with ArUco**, NumPy, Pillow and Matplotlib. USB capture also needs Linux `ip`, the existing `ipheth` tether driver and a desktop for preview. Video-file analysis needs FFmpeg/ffprobe. No GPU is required. Do not mix this environment with the legacy NEMO environment.

```bash
/usr/bin/python3 -B -m unittest discover -s tests -q
```

The [bundled numerical profile](data/iphone-calibration-fit-20261111-015359-refined/calibration.json) is the original autofocus-enabled provisional calibration. It is device/settings-specific, not a universal iPhone calibration. Private source images and sessions stay local. See the [validation record](../docs/validation.md#aruco-positioning) for measured results and calibration limits.

See the [upright-marker camera guide](docs/camera_benches.md#upright-marker-distance-movement-and-replay) for repeatable distance, motion, and offline replay procedures.
