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

For the pending medium test: A is the existing medium location, B is a known sideways offset, then return to A. The user selected **800 mm**; enter `800` rather than accepting the runner's older `240` suggestion. Ten widths of the measured 80 mm black square can be used as a physical placement guide. Record placement uncertainty; an eyeballed distance cannot validate scale. This checks relative movement and return repeatability, not medium's absolute camera distance.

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
