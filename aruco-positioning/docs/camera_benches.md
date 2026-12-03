# iPhone camera benches

Run these commands from `aruco-positioning/` with system Python from a desktop terminal. Connect the iPhone with a USB data cable, enable Personal Hotspot for USB tethering, and keep DroidCam open on the unlocked phone. The bundled provisional calibration uses the rear main lens at 1×, landscape, and 1920×1080. Keep the drone unpowered during these camera benches.

## Upward-facing ArUco height test

Fix the iPhone with its rear main camera pointed **straight up**, using the calibrated 1× lens and DroidCam stream settings. Hold a flat `DICT_4X4_50` ID 1 tag facing down above the lens, with the white margin visible. Use a support if possible. If the tag is on the Crazyflie, disconnect the battery and remove all four propellers. Measure vertically **from the camera lens to the tag plane**, and measure the side of the black square in millimetres.

```bash
/usr/bin/python3 -B tools/aruco_height_test.py --marker-mm 30 --heights-cm 30 50 75 100 30
```

Replace the example size and heights with your measurements. The repeated last height checks whether the depth estimate returns to the starting value. Each height has a 10-second positioning countdown followed by a 10-second hold. `--manual-stages` lets you take as long as needed to position the tag. `--seconds` changes hold duration, `--stage-delay` changes the countdown, and `--plan-only` writes the plan without opening the camera. Press Q or Escape in the preview to stop the run.

The timestamped folder under `data/iphone-aruco-height-*` holds `height_report.json` and one capture folder per trial. Share the report for review. Per height it records detection and pose counts over processed frames after the first two seconds, marker size in pixels, planar ambiguity, raw and screened camera Z, and screened median error against the measured height. The error is interpretable when the camera points straight up and both phone and tag stay fixed during the clip. The current diagnostic pose screens apply. This test measures static performance at the selected heights. Flight coverage, latency, and estimator fusion require separate checks.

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
