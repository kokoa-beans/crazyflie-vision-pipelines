# iPhone camera benches

Run these commands from `aruco-positioning/` with system Python from a desktop terminal. Connect the iPhone with a USB data cable, enable Personal Hotspot for USB tethering, and keep DroidCam open on the unlocked phone. The bundled provisional calibration uses the rear main lens at 1×, landscape, and 1920×1080. Keep the drone unpowered during these camera benches.

## Upward-facing ArUco height test

Fix the iPhone with its rear main camera pointed **straight up**. Use the calibrated 1× lens and DroidCam stream settings. Hold a flat `DICT_4X4_50` ID 1 tag facing down with its white margin visible. Point the printed top edge toward the drone's nose, or treat it as forward if testing the tag by hand. If the tag is on the Crazyflie, disconnect the battery and remove all four propellers. Measure the black square's side in millimetres.

```bash
/usr/bin/python3 -B tools/aruco_height_test.py --marker-mm 40
```

The runner counts down once and records one continuous 60-second clip. The preview shows estimated XYZ, tag axes, and yaw, pitch and roll. Start level and hold until angle estimates appear. If the orientation stays unavailable, try shifting the level tag slightly off center. The first unambiguous orientation becomes the fixed zero for angles. Yaw is around the starting up axis, positive pitch is nose up, and positive roll drops the drone's right side. The preview labels estimates that rely on tracking history.

Move one way at a time so the trace is easy to interpret. Start with a slow lift and descent, slide left and right at a fixed height, turn about 90° in yaw, then gently pitch nose up and down and roll left and right. Return to the starting pose and hold briefly. Leave a few seconds between motions so at least one photo captures each held pose. Press Q or Escape in the preview to end early.

The timestamped folder under `data/iphone-aruco-height-*` holds `height_report.json` and `pose_trace.csv`. The trace has one row per processed frame. Rejected values are blank. A raw JPEG is saved about every two seconds, and its relative path appears alongside the estimate for that same frame. Send the report, CSV, and any sample images you want to compare. Height is camera Z above the lens, and the angle estimates are relative to the start. Use a ruler or angle reference if you need numerical error during a particular movement.

Use `--seconds` for a longer clip, `--photo-every-s` to change the image interval, or `--plan-only` to check the plan offline. For a separate stationary height check, `--heights-cm 30 50 75 30` records one clip per measured height and compares the screened median against each reference.

### Stationary detector check

Support the powered-off drone with the tag level at the intended hover height, centered above the fixed phone. Keep both still through the full clip. Measure the vertical distance from the lens to the tag. Run once with the example height replaced by your measured height:

```bash
/usr/bin/python3 -B tools/aruco_height_test.py --marker-mm 40 --heights-cm 60 \
  --seconds 30 --corner-mode fast
```

`fast` searches at half resolution, then refines corners in the original image. It falls back to a full-resolution search for weak or ambiguous detections. The report includes detection and screened XYZ counts, the longest observed gap without screened XYZ, and p95 JPEG-arrival-to-pose time on the laptop. Run the same command with `--corner-mode legacy` for a baseline using the same fixed setup and lighting. These are camera-only checks.

## Markerless iPhone pose bench

This first pass tests whether the phone can see enough detail to estimate the powered-off drone's pose. It uses the four motor hubs as manual image landmarks. The pose solver assumes a flat square and uses the measured distance between opposite motor shafts for scale. Keep the battery disconnected and all four propellers removed. No paper tag or radio connection is needed.

Fix the phone at a raised, oblique angle. Use the same rear lens, 1× zoom, and 1920×1080 DroidCam settings as the provisional calibration. Make sure you can see all four hubs and recognize which side is the nose. Keep the drone parked on a marked spot at its initial heading for the first 15 seconds once recording starts. Then rotate the drone in place by about 90° at a time, pausing about six seconds at each heading before returning to the starting heading. Start close for the first run.

```bash
session="data/iphone-drone-pose-$(date +%Y%m%d-%H%M%S)"
/usr/bin/python3 -B -m webcam_bench usb-stream \
  --width 1920 --height 1080 --seconds 50 --preview --save-frame-every 1 --output "$session"
```

Measure an opposite motor-shaft diagonal in millimetres and replace `MEASURED_MM` below. Check both diagonals if possible. If they differ appreciably, the square model is only an approximation. Use a fresh calibration if the capture uses different optics or stream settings.

```bash
cal=data/iphone-calibration-fit-20261111-015359-refined/calibration.json
/usr/bin/python3 -B tools/iphone_drone_pose_bench.py \
  --session "$session" --calibration "$cal" --hub-diagonal-mm MEASURED_MM \
  --output "$session/drone_pose.json"
```

Click each hub in order **front left → front right → rear right → rear left** using the drone's perspective. Press Enter to accept, U to undo, or S to count a frame as unavailable when a hub or the nose direction is unclear. Q saves a partial review. To score the original stationary hold separately, repeat with `--stationary --end-s 12` and a new output filename. Use that option only if the drone and camera stayed still at one heading throughout the selected window.

The JSON reports reviewed-sample coverage, bad fits, planar ambiguity, camera-relative XYZ, and heading relative to the first usable orientation. Stationary spread includes manual click variation. Pose candidates and reprojection error describe reconstruction with the supplied labels and calibration. Automatic detection, room-frame accuracy, and stream-to-control latency are outside this test.

## Upright-marker distance, movement, and replay

Mount the phone at the raised viewing angle. Use one tag in the frame.

```bash
/usr/bin/python3 -B tools/distance_test.py
/usr/bin/python3 -B tools/medium_displacement_test.py
```

Run one experiment at a time. Both prompt before each 30-second stationary recording and create a fresh output folder. The displacement runner explicitly selects `--corner-mode scale-aware-v2`; other USB commands default to `legacy`.

The measured A/B/A test is postponed. The unmeasured motion test records **five separate 20-second clips**: still, translation, tilt/rotation, return-to-start still, and cover/recovery. Before **each test type**, the runner shows its instructions and waits until you type `ready`, then counts down five seconds. Enter alone does not start it; `q` cancels and Ctrl+C interrupts the countdown. Keep the phone fixed and drone off. Pauses between clips are unlimited.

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
