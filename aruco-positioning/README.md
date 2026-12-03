# External iPhone / ArUco positioning

A fixed iPhone 11 views one measured **80 mm black-square ArUco ID 1** marker. The laptop estimates marker-center XYZ and orientation. Camera/replay tools have no radio interface; a separate explicit opt-in bench sends diagnostic position packets with propulsion physically disabled. No arming or movement interface is implemented here.

[Print the single 80 mm marker (A4 PDF)](assets/webcam_marker_v1/aruco_id1_80mm_print.pdf) at **100% / Actual size**, with Fit to page disabled. Cut along the dotted 100 mm outer outline, retaining the white border around the 80 mm black square. Show only one ID 1 marker. Printer scaling still needs checking; the PDF alone does not verify the printed dimensions. Regenerate with `/usr/bin/python3 -B tools/render_print_marker.py` (Matplotlib, no camera/radio).

## Markerless iPhone pose bench

This first pass tests whether the phone can see enough detail to estimate the powered-off drone's pose. It uses the four motor hubs as manual image landmarks. The pose solver assumes a flat square and uses the measured distance between opposite motor shafts for scale. Keep the battery disconnected and all four propellers removed. No paper tag or radio connection is needed.

Fix the phone at a raised, oblique angle. Use the same rear lens, 1× zoom, and 1920×1080 DroidCam settings as the provisional calibration. Make sure you can see all four hubs and recognize which side is the nose. Keep the drone parked on a marked spot at its initial heading for the first 15 seconds once recording starts. Then rotate the drone in place by about 90° at a time, pausing about six seconds at each heading before returning to the starting heading. Start close for the first run.

```bash
cd /home/black-book/Projects/crazyflie-vision-pipelines/aruco-positioning
session="data/iphone-drone-pose-$(date +%Y%m%d-%H%M%S)"
/usr/bin/python3 -B -m webcam_bench usb-stream \
  --width 1920 --height 1080 --seconds 50 --save-frame-every 1 --output "$session"
```

Measure an opposite motor-shaft diagonal in millimetres and replace `MEASURED_MM` below. Check both diagonals if possible. If they differ appreciably, the square model is only an approximation. Use a fresh calibration if the capture uses different optics or stream settings.

```bash
cal=/home/black-book/Projects/crazyflie-room-navigation/data/iphone-calibration-fit-20261111-015359-refined/calibration.json
/usr/bin/python3 -B tools/iphone_drone_pose_bench.py \
  --session "$session" --calibration "$cal" --hub-diagonal-mm MEASURED_MM \
  --output "$session/drone_pose.json"
```

Click each hub in order **front left → front right → rear right → rear left** using the drone's perspective. Press Enter to accept, U to undo, or S to count a frame as unavailable when a hub or the nose direction is unclear. Q saves a partial review. To score the original stationary hold separately, repeat with `--stationary --end-s 12` and a new output filename. Use that option only if the drone and camera stayed still at one heading throughout the selected window.

The JSON reports reviewed-sample coverage, bad fits, planar ambiguity, camera-relative XYZ, and heading relative to the first usable orientation. Stationary spread includes manual click variation. Pose candidates and reprojection error describe reconstruction with the supplied labels and calibration. They do not measure automatic detection, room-frame accuracy, or stream-to-control latency.

## Upward-facing ArUco height test

Fix the iPhone with its rear main camera pointed **straight up**, using the calibrated 1× lens and DroidCam stream settings. Hold a flat `DICT_4X4_50` ID 1 tag facing down above the lens, with the white margin visible. Use a support if possible. If the tag is on the Crazyflie, disconnect the battery and remove all four propellers. Measure vertically **from the camera lens to the tag plane**, and measure the side of the black square in millimetres.

```bash
cd /home/black-book/Projects/crazyflie-vision-pipelines/aruco-positioning
/usr/bin/python3 -B tools/aruco_height_test.py --marker-mm 30 --heights-cm 30 50 75 100 30
```

Replace the example size and heights with your measurements. The repeated last height checks whether the depth estimate returns to the starting value. Each height has a 10-second positioning countdown followed by a 10-second hold. `--manual-stages` lets you take as long as needed to position the tag. `--seconds` changes hold duration, `--stage-delay` changes the countdown, and `--plan-only` writes the plan without opening the camera. Press Q or Escape in the preview to stop the run.

The timestamped folder under `data/iphone-aruco-height-*` holds `height_report.json` and one capture folder per trial. Share the report for review. Per height it records detection and pose counts over processed frames after the first two seconds, marker size in pixels, planar ambiguity, raw and screened camera Z, and screened median error against the measured height. The error is interpretable when the camera points straight up and both phone and tag stay fixed during the clip. The current diagnostic pose screens apply. This test measures static performance at the selected heights. Flight coverage, latency, and estimator fusion require separate checks.

## Current priority: first close-range hover

The hover is now a prerequisite for the [AI-Deck-driven following MVP](../docs/model_driven_mvp.md). ArUco observes only the drone marker and provides supporting position feedback. The trained onboard model remains responsible for following intent; no second person marker is required.

The user chose to defer medium improvements while progressing toward flight. [The issue remains open with evidence](../docs/issues/001-medium-tracking.md). Screening has not been lowered; medium flight is unsupported. Next is the [combined propulsion-disabled estimator bench](docs/estimator_bench.md): establish a diagnostic room frame within the same session, send accepted XYZ and log the onboard estimate. Software/mocked checks do not establish physical readiness. Body offset, delay, flight-quality alignment and integrated stop/watchdogs remain outstanding before takeoff.

The marker is operator-reported mounted upright facing the phone. The user chose to combine mounting/sign checks with estimator integration rather than repeat a separate camera-only test. Run the following yourself from this directory, using the saved local URI (change it if your aircraft URI changed):

```bash
/home/black-book/.pyenv/versions/3.10.20/bin/python3 -B tools/integrated_estimator_bench.py \
  --bench-radio --uri radio://0/90/2M/E7E7E7E704 \
  --motor-safety mixed-two-two --configure-ekf
```

`mixed-two-two` means two motors electrically disconnected and the **other two** propellers physically removed; every motor still carrying a propeller must be disconnected. Check with power disconnected; the runner requires a fresh `disabled` confirmation before prompting you to power the drone. Use `--motor-safety props-removed` instead if all four propellers are removed. Close cfclient/other control clients. After one initial `ready`, routine stages start **automatically after a 10-second countdown** in a large high-contrast cue window. Return to START during each countdown; move only on the action cue. One explicit `aligned` confirmation remains before any position packets. Per-test notes are deferred to the end. `--stage-delay N` adjusts the delay; `--manual-stages` restores repeated readiness prompts; `--no-cue-window` explicitly selects terminal-only operation. `--configure-ekf` explicitly permits only `stabilizer.estimator=2` and `kalman.resetEstimation=1/0`; omit it to refuse all parameter writes. The default without `--bench-radio`, or explicit `--plan-only`, opens no hardware or GUI.

The runner logs onboard position first, starts one continuous camera stream, samples START/UP/initial-nose FORWARD/LEFT, fits an orthonormal diagnostic frame and requires operator confirmation before any external-position packet. Three 30 s feeding tests follow: stationary, hand movement and cover/recovery. Feeding is off between tests. Follow the **large visual action cues**, timed from each test rather than the continuous camera preview. Press F11 in the cue window for fullscreen; Escape/Q/closing it stops further feeding. A fresh pose is required for each packet; rejected/stale samples are not resent. No arming or motion commands are implemented. Send the printed session folder for offline review. Physical integration is pending; no camera/aircraft operation was started by the agent. [Detailed protocol and limits](docs/estimator_bench.md#current-step-combined-estimator-integration).

First user-run attempt: radio logging produced 624 onboard samples; START alignment passed, UP failed, **zero external positions sent**. The operator moved after the countdown, while the first sampler aborted immediately on a variable two-second window. Fixed: the sampler waits for a full stable two-second window within 12 s, preserving the 0.03 model-m radius limit. On timeout, automatic mode repeats the endpoint after another countdown (maximum three attempts); manual mode offers typed `retry`. A direction window requires the existing 0.08 model-m shift away from its freshly sampled START, so waiting at START cannot be mistaken for a moved endpoint. [Aggregate attempt review](../docs/evidence/integration_attempt_20261117.json).

Second user-run attempt: 784 onboard samples, 689/694 camera frames XYZ-eligible, all four endpoints accepted, **zero external positions sent**. The initial-origin UP/FORWARD angle was73.8deg versus the75.5–104.5deg screen; it stopped before feeding. The operator confirmed returning to the same START/heading; actual placement error versus vision bias cannot be separated. Fixed workflow: **10 s return-to-START countdown → HOLD START for a fresh stable local baseline → MOVE → HOLD → ACCEPTED**. Each direction is now measured from that local baseline, which must remain within0.10 model-m of the first START. The unchanged perpendicularity/LEFT checks run immediately and retry only the failed direction, without reconnecting or making you finish the rest first. [Aggregate geometry review](../docs/evidence/integration_directions_20261117.json). Physical retest, ArUco fusion and flight readiness remain pending.

The visual window and terminal cue **MOVE → STOP/HOLD → ACCEPTED** during alignment, timed **MOVE UP/FORWARD/LEFT** during movement, and **SHOW → COVER → UNCOVER** during loss/recovery. Each test ends with **FINISHED / Feed Off** before the next ten-second preparation countdown. The window runs in system Python/Tk; its renderer was reviewed offline, without opening a live window, camera or radio.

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

### Latest medium movement test — 2026-11-16

All five user-run clips completed with the candidate v2 detector, separate readiness and five-second countdowns. All 90 original JPEG samples passed hash/dimension checks; receiver accounting and logged quality replay matched. JPEG receipt stayed around 30 FPS; processing was 11.7–12.4 FPS. No receiver errors or host-age rejections occurred. These host timings do not establish exposure age.

| Clip | Detected / raw XYZ | XYZ accepted |
| --- | ---: | ---: |
| Still | 214/217 (98.6%) | 0/217 |
| Movement | 140/227 (61.7%) | 0/227 |
| Tilt/rotation | 197/220 (89.5%) | 0/220 |
| Return still | 216/221 (97.7%) | 0/221 |
| Cover/recovery | 143/229 (62.4%) | 0/229 |

![Latest physical medium movement checks](../docs/figures/medium_motion_20261116.png)

Full-clip denominators include startup. All 910 raw XYZ estimates failed the unchanged 30 px size screen; the stationary marker's reported shortest edge was about 18–19 px. The other 204 frames had no detection. All 1,114 controller-preview samples stayed blocked and acquired no origin.

The longest movement detection loss was 2.73 s. The 6.87 s cover-clip detection gap agrees with the operator's roughly seven-second cover; exact uncover/recovery latency remains unknown. After 10 s, raw range population standard deviations in the two operator-confirmed still clips were 30.9 and 29.7 mm, including possible hand motion. Their raw median positions differed by 0.215 m, but exact marker-center/facing replication was not verified, so this is not a measured return error or accuracy result.

**Reliable medium positioning remains unresolved.** Next, improve marker pixel coverage at the same medium region—for example, bring the fixed phone closer while retaining the same lens/settings—and repeat movement/loss checks. The earlier 50–80 px target is a diagnostic starting point, not a validated flight threshold. Screening has not been relaxed. Private contact sheets, raw trajectories and previews stay local; [aggregate evidence and source hashes](../docs/evidence/medium_motion_20261116.json) are published.

### Earlier stationary and synthetic comparisons

After startup, the original stationary comparison had close XYZ acceptance **198/198**, medium detection **175/193** but XYZ acceptance **0/193**, and far detection **0/193**. Physical ranges were not measured; close/medium/far are fixed reference locations. The target is reliable operation through medium.

![Physical stationary ArUco availability at close, medium and far](../docs/figures/aruco_availability.png)

[Numerical counts and window](../docs/evidence/aruco_distance.json). Missing detections remain in the denominator; this is availability, not metric accuracy.

The corner candidate reduced synthetic small-marker corner error and variation on matched medium JPEG samples. It has tradeoffs; the new physical movement capture above still failed medium XYZ screening, and no measured displacement accuracy test has passed. Medium remains below the unchanged 30-pixel size screen. Raw `pose` values remain logged when `pose_quality` rejects display eligibility.

![Original versus candidate corner error on synthetic markers of known geometry](../docs/figures/corner_refinement.png)

This is a **synthetic** known-corner benchmark, not measured physical XYZ accuracy. Both methods detected 119/128 cases; error medians use detected cases only. Development data were reused, and the candidate is worse at some intermediate scales. [Numerical data](../docs/evidence/corner_benchmark.json) · [source hashes](../docs/evidence/provenance.json).

Host receipt/residence timing is not exposure age or end-to-end latency. Orientation can be planar-ambiguous; history-guided selection remains uncertain. All control-readiness flags remain false. Remaining work includes reference/displacement checks, loss/tilt visibility, delay measurement, room/body transforms and separately validated aircraft estimator/stop/watchdog integration. Q/Escape stops the camera preview only.
