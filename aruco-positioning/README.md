# External iPhone positioning

A fixed iPhone faces upward under the launch area and streams video to the laptop over USB. The laptop locates the ArUco tag on the drone’s underside and sends screened position updates over Crazyradio. The onboard estimator combines those updates with its own sensors so the drone can hold position.

![The same underside tag seen from the upward-facing iPhone at two estimated depths in a hand-carried sweep.](../docs/figures/aruco_sweep_camera_views.png)

The phone saw a larger tag at about 31 cm and a smaller one at about 73 cm of estimated camera depth. Both images use the same crop scale. [Sweep evidence](../docs/aruco_bench_results.md#did-the-drones-position-estimate-follow-the-camera) · [40 cm flight video](../docs/media/README.md)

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

## From camera to position hold

```mermaid
flowchart TD
    Tag["Underside ArUco tag"] --> Phone["Upward-facing iPhone"]
    Phone -->|USB video| Detect["Laptop · detect tag and estimate pose"]
    Detect --> Screen["Check geometry and transform XYZ to launch coordinates"]
    Screen -->|Crazyradio external position| Filter["Crazyflie onboard estimator"]
    IMU["Onboard sensors"] --> Filter
    Filter --> Controller["Position and height controller"]
```

Camera pose is measured in metres relative to the lens, with X pointing image-right, Y image-down, and Z along the lens axis. The radio update uses the launch coordinate frame.

In the hand-carried sweep, camera and onboard XYZ estimates agreed closely and the recorded motor output stayed at zero. The stop checks recorded zero motor output and supervisor lock after manual stop, tracking loss, and watchdog expiration. The powered flight then completed a 10-second hold at a 40 cm target height and landed. Absolute position accuracy and camera exposure latency remain unmeasured. [Illustrated bench results](../docs/aruco_bench_results.md) · [Powered flight evidence](../docs/validation.md#api-12-hover-and-first-ai-deck-yaw-follow--2026-12-07)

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
