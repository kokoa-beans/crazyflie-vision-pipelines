# External iPhone / ArUco positioning

A fixed iPhone 11 views one measured **80 mm black-square ArUco ID 1** marker. The laptop estimates marker-center XYZ and orientation. This is a diagnostic positioning pipeline with **no radio, arming or motor interface**.

## Data flow

```mermaid
flowchart LR
    A[Fixed iPhone / DroidCam] --> B[Source-bound USB MJPEG]
    B --> C[Newest JPEG slot]
    C --> D[ArUco corners + IPPE poses]
    D --> E[Separate XYZ / orientation screens]
    E --> F[Preview + raw / quality logs]
```

Coordinates are OpenCV camera coordinates in metres: **X image-right, Y image-down, Z forward**, origin at the camera and position at marker center. Camera Z is not floor height or slant range. Room alignment and marker-to-drone transforms are pending.

## Source map

| Path | Purpose |
| --- | --- |
| `webcam_bench/usb.py`, `latest.py` | USB route validation, MJPEG capture, newest-frame buffer and timing |
| `webcam_bench/core.py` | Original marker detector |
| `webcam_bench/pose.py`, `pose_quality.py` | Calibration, raw IPPE poses, quality screens and rendering |
| `webcam_bench/corner_probe.py` | Experimental scale-aware corner refinement, explicit opt-in |
| `tools/distance_test.py` | User-run stationary close/medium/far captures |
| `tools/medium_displacement_test.py` | User-run medium A/B/A displacement and return captures |
| `tools/medium_motion_test.py` | Current user-run, unmeasured medium movement/loss check |
| `webcam_bench/relative_preview.py`, `tools/preview_relative_controller.py` | Pure, logged-only correction policy and offline replay plot; no transport or aircraft API |
| `tools/review_latest_pose.py`, `compare_distance_test.py` | Offline original-image verification and capture comparison |
| `tools/validate_corner_probe.py` | Offline synthetic and saved-image detector comparisons |

## Environment and offline checks

The original validated host used system Python 3.12, OpenCV **4.6 with ArUco**, NumPy, Pillow and Matplotlib. USB capture also needs Linux `ip`, the existing `ipheth` tether driver and a desktop for preview. Video-file analysis needs FFmpeg/ffprobe. No GPU is required. Do not mix this environment with the legacy NEMO environment.

```bash
/usr/bin/python3 -B -m unittest discover -s tests -q
```

The numerical profile under `data/iphone-calibration-fit-20261111-015359-refined/` is the original autofocus-enabled provisional calibration. It is device/settings-specific, not a universal iPhone calibration. Private source images and sessions are excluded. Calibration fit error is not centimetre position accuracy.

## User-run camera tests

Keep the drone off, phone fixed and raised, rear main camera at 1×, USB tethering enabled and DroidCam foreground. Expose only one ID 1 marker; keep the smaller duplicate covered. Commands below start camera captures only when the user runs them.

```bash
/usr/bin/python3 -B tools/distance_test.py
/usr/bin/python3 -B tools/medium_displacement_test.py
```

Run one experiment at a time. Both prompt before each 30-second stationary recording and create a fresh output folder. The displacement runner explicitly selects `--corner-mode scale-aware-v2`; other USB commands default to `legacy`.

The measured A/B/A test is postponed. The next check needs no ruler and records **five separate 20-second clips**: still, translation, tilt/rotation, return-to-start still, and cover/recovery. Before **each test type**, the runner shows its instructions and waits until you type `ready`, then counts down five seconds. Enter alone does not start it; `q` cancels and Ctrl+C interrupts the countdown. Keep the phone fixed and drone off. Pauses between clips are unlimited.

For the cover/recovery clip, show the marker for roughly the first five seconds of preview elapsed time, cover it for about two seconds, then uncover and hold it visible. Record actual deviations in the notes. Each clip opens a fresh stream and resets quality history; the cover and recovery happen within the same clip, so that transition stays continuous.

```bash
/usr/bin/python3 -B tools/medium_motion_test.py
```

Send the printed test folder for review. It contains `test_plan.json` and `still/`, `translation/`, `tilt_rotation/`, `return_still/`, `cover_recovery/`. XYZ may remain rejected at medium; raw estimates remain available. Confirm stationary/cover intervals before assigning jitter or recovery timings. This check cannot establish metric movement scale.

After a capture, the offline controller preview can be generated without opening any stream:

```bash
/usr/bin/python3 -B tools/preview_relative_controller.py \
  --session data/YOUR_TEST_FOLDER/translation \
  --output data/relative-preview-NEW
```

Replay one clip at a time; do not treat the pauses/reconnections as continuous tracking. The plot separates unscreened raw relative motion from quality-gated proposals. The controller anchors only to the first eligible position in that replay, applies a 3 cm deadband and a 0.1 model-m/s vector cap, and emits zero for rejected/old/gapped samples. These are illustrative preview parameters, not flight limits. No eligible position means no origin and no correction proposals. Receipt timing does not establish sensor freshness; this offline tool is not a flight watchdog.

For an optional later measured test, A is medium, B is a known sideways offset, then return to A. The user selected **800 mm**; enter `800` instead of accepting the older `240` suggestion. Ten measured marker widths can guide placement, with uncertainty recorded. An eyeballed offset cannot validate scale.

For a plan without any camera, display, route query or capture subprocess:

```bash
/usr/bin/python3 -B tools/medium_displacement_test.py --plan-only
```

## Current findings and limitations

After startup, the original stationary comparison had close XYZ acceptance **198/198**, medium detection **175/193** but XYZ acceptance **0/193**, and far detection **0/193**. Physical ranges were not measured; close/medium/far are fixed reference locations. The target is reliable operation through medium.

![Physical stationary ArUco availability at close, medium and far](../docs/figures/aruco_availability.png)

[Numerical counts and window](../docs/evidence/aruco_distance.json). Missing detections remain in the denominator; this is availability, not metric accuracy.

The corner candidate reduced synthetic small-marker corner error and variation on matched medium JPEG samples. It has tradeoffs and has not passed a new physical displacement test. Medium remains below the unchanged 30-pixel size screen. Raw `pose` values remain logged when `pose_quality` rejects display eligibility.

![Original versus candidate corner error on synthetic markers of known geometry](../docs/figures/corner_refinement.png)

This is a **synthetic** known-corner benchmark, not measured physical XYZ accuracy. Both methods detected 119/128 cases; error medians use detected cases only. Development data were reused, and the candidate is worse at some intermediate scales. [Numerical data](../docs/evidence/corner_benchmark.json) · [source hashes](../docs/evidence/provenance.json).

Host receipt/residence timing is not exposure age or end-to-end latency. Orientation can be planar-ambiguous; history-guided selection remains uncertain. All control-readiness flags remain false. Remaining work includes reference/displacement checks, loss/tilt visibility, delay measurement, room/body transforms and separately validated aircraft estimator/stop/watchdog integration. Q/Escape stops the camera preview only.
