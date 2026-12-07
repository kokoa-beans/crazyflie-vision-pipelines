# External iPhone positioning

A fixed iPhone streams JPEGs to the laptop over a USB tether. The laptop tracks an ArUco tag and estimates its position and orientation. The props-off estimator bench sends screened XYZ positions to the Crazyflie and records its response.

## Start here

| Goal | Guide |
| --- | --- |
| Fly the 40 cm hover with AI-Deck heading follow | [Follow flight runbook](../docs/follow_flight.md) |
| Print and measure a tag | [80 mm ArUco ID 1 print sheet](assets/webcam_marker_v1/aruco_id1_80mm_print.pdf). Print at actual size, keep the white border, and measure the black square. |
| Watch the tag and record a camera-only sweep | [Upward-facing ArUco height test](docs/camera_benches.md#upward-facing-aruco-height-test) · [Bent-tag preview](docs/camera_benches.md#compare-the-bent-tag-position-estimate) |
| Check the onboard position estimate and stop behavior | [Propellers-off bench](docs/estimator_bench.md#propellers-off-hover-checks) |
| Review the ArUco height check, launch telemetry, and simulated delayed liftoff | [ArUco-assisted hover](docs/estimator_bench.md#short-aruco-assisted-hover-demo) · [Direct-thrust simulation](docs/estimator_bench.md#simulate-direct-thrust-at-liftoff) |
| Verify the 500 ms firmware cutoff and limit readback with propellers off | [Propellers-off pulse check](docs/estimator_bench.md#onboard-pulse-check) · [API 10 tracking cutoffs](../docs/validation.md#api-10-powered-tracking-cutoffs) |
| Review collective commands during and after the handoff | [API 9 hardware results](../docs/validation.md#api-9-props-off-pass-and-powered-motor-lock) · [API 8 results](../docs/validation.md#api-8-slower-reduction-after-the-handoff) |
| Check timing and replay saved launches | [Launch latency](../docs/validation.md#api-10-aruco-delivery-and-fusion-timing) · [Offline XY prediction](../docs/validation.md#offline-xy-prediction-on-recorded-launches) · [Camera latency across three workloads](../docs/validation.md#camera-latency-follow-up-across-three-workloads) · [Camera speed and accuracy replays](../docs/validation.md#ground-truth-and-reduced-resolution-experiments) · [Camera-to-estimator timing](docs/estimator_bench.md#measure-camera-to-estimator-latency) |
| Try the upright-marker setup | [Upright-marker bench](docs/estimator_bench.md#upright-marker-estimator-bench) |
| Review saved footage without a printed tag | [Markerless motor-hub bench](docs/camera_benches.md#markerless-iphone-pose-bench) |

The latest hand-carried sweep recorded close agreement on all three axes and short tracking gaps. Manual stop, tag-loss cutoff, and the onboard watchdog each produced zero motor output and a supervisor lock. Saved frames show propellers attached during these bench sessions. Powered 40 cm hovers have since completed with confirmed landings ([flight results](../docs/validation.md#api-12-hover-and-first-ai-deck-yaw-follow--2026-12-07)). Absolute position accuracy and exposure latency remain unmeasured. [Illustrated results](../docs/aruco_bench_results.md)

## Data flow

```mermaid
flowchart LR
    A[iPhone USB stream] --> B[Newest JPEG]
    B --> C[ArUco pose estimate]
    C --> D[Position and orientation checks]
    D --> E[Preview, photos and logs]
    D --> F[Crazyflie estimator in radio bench mode]
```

Camera coordinates are in metres. X points image-right, Y image-down, and Z along the lens axis. Positions refer to the tag centre. The props-off estimator bench expresses position relative to its starting pose.

## Code map

| Path | Purpose |
| --- | --- |
| `webcam_bench/usb.py`, `webcam_bench/latest.py` | USB capture, newest-frame buffer and timing |
| `webcam_bench/core.py`, `webcam_bench/corner_probe.py` | Marker detection and corner refinement |
| `webcam_bench/pose.py`, `webcam_bench/pose_quality.py` | Calibration, pose estimation and screening |
| `webcam_bench/extpos_bridge.py` | Coordinate transform and position feed screening |
| `tools/aruco_hover_demo.py`, `tools/bench_cue_window.py` | Hover and follow runner, guided checks, and the camera/AI-deck dashboard |
| `tools/follower_bench.py`, `webcam_bench/deck_preview.py`, `webcam_bench/deck_recorder.py` | AI-Deck result reader, window snapshot and background frame recorder |
| `tools/battery_check.py`, `tools/export_deck_frames.py` | Read-only battery check; offline export of saved deck frames |
| `tools/replay_liftoff_comparison.py` | Offline height comparison using the compiled firmware routine and local logs |
| `tools/aruco_height_test.py`, `tools/iphone_drone_pose_bench.py` | Camera-only height sweep and saved-frame motor-hub review |

## Environment

Camera tools use system Python 3.12 with OpenCV 4.6 and ArUco support, NumPy, Pillow and Matplotlib. USB capture requires Linux `ip` and the `ipheth` driver. Live desktop cues use Tk and video-file analysis uses FFmpeg. Radio logging uses the [cflib host environment](../aideck-person-following/README.md#check-the-packaged-application).

From this directory, run the offline tests:

```bash
/usr/bin/python3 -B -m unittest discover -s tests -q
```

The [bundled calibration](data/iphone-calibration-fit-20261111-015359-refined/calibration.json) is provisional and specific to the original iPhone and camera settings. [Medium-range tracking remains deferred](../docs/issues/001-medium-tracking.md).
