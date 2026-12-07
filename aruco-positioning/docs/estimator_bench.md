# ArUco estimator and bench guide

Start with the [props-off checks](#propellers-off-hover-checks) for the underside tag and the required bench setup. Use the upright-marker and timing procedures for their specific diagnostic questions. [Validation results](../../docs/validation.md)

## Propellers-off hover checks

Use a fixed, upward-facing phone and a level stand that leaves the centered underside tag visible. Point the printed top of the tag toward the drone's nose. Disconnect power before removing **all four propellers**, and keep your hands clear of the motor shafts. Close other radio clients.

From `aruco-positioning/` in the cflib host environment, replace `40` with the measured black-square width in millimetres. Type **props removed** when asked. The runner displays the radio target before connecting. The default is `radio://0/90/2M/E7E7E7E704`, with `--uri` available to override it.

```bash
python -B tools/aruco_hover_demo.py --bench axes --props-off --marker-mm 40
```

### Position sweep

Keep the drone level and still until the camera has five continuous seconds of a sharp, steady tag view with consistent orientation. The progress bar resets when that view changes. The runner uses the heading at START to set forward. When **SWEEP UP AND DOWN** appears, lift and lower the drone smoothly for 30 seconds, using any range that keeps the tag in view.

| Window cue | What to do |
| --- | --- |
| **FIND THE TAG** | Bring the tag into the camera view. |
| **CHECK THE TAG** | Check focus, lighting, and whether the tag's four corners are visible. |
| **TAG LOOKS TILTED** | Level the drone and check the phone angle. |
| **KEEP THE DRONE STILL** | Set the drone down and let the bar fill. |

The window shows the camera, estimated tag XYZ, and whether the Crazyflie is receiving positions. **Tag orientation** shows estimated tilt against a dashed level outline. The arrow points toward the printed top. An amber outline indicates a second plausible orientation. Yaw, pitch, and roll are relative to the first clear view. If the image freezes, the window clears the readings. Click **Stop**, press **Esc** or **Q**, or close the window to stop. **F11** toggles fullscreen. Use `--no-cue-window` for terminal-only operation.

The `axes` test sends screened XYZ and logs paired camera and onboard readings in `vertical_sweep.jsonl`. It sends zero trajectory commands. To pass, the vertical movement must exceed the camera's variation at START, and the height traces must have a correlation above 0.5. The test checks that the onboard estimate responds to the camera feed. Absolute accuracy and delay need separate measurements. [Recorded position results](../../docs/validation.md#aruco-position-check--2026-12-04)

### Stop checks

Use the same command with each mode below in place of `axes`. Keep the drone on the stand and press **T** in the terminal once when prompted. These tests send the same takeoff command as the hover demo to briefly spin the bare motors. The bench defaults to an 8 cm command and cuts on a six-second motor-test deadline if the expected trigger hasn't occurred. Visually confirm that the motors turn and stop. The script checks motor output telemetry and the supervisor lock. [Bitcraze motor PWM logs](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/api/logs/#motor)

| Mode | Action and expected evidence |
| --- | --- |
| `manual` | Click **Stop** or press **Q** when prompted. Fresh telemetry must show all four motor PWM values at zero and the supervisor locked. |
| `tracking` | Block the view when **COVER** appears. Wait for the zero-output prompt, then **UNCOVER**. The host should cut after roughly 0.5 seconds without a usable position under the default settings. The tag must reappear while the supervisor remains locked and all four PWM values stay at zero. |
| `watchdog` | Keep the view clear. The runner stops sending keepalives as soon as all four motors show positive PWM and continues receiving telemetry. The onboard watchdog should lock and cut output without a host stop command. A missing confirmation triggers a fallback stop and a failed check. |

Power-cycle the Crazyflie after each motor check to clear the latch. Each run prints the path to `summary.json` and saves host-timestamped readings in `bench_telemetry.jsonl` alongside the camera trace. The watchdog run exercises loss of keepalive delivery with the radio receiver available for readback. Timing includes telemetry sampling and return delay. Flight stability and altitude accuracy still need physical validation. [Bitcraze supervisor watchdog](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/supervisor/#emergency-stops)

The props-off modes save original stream JPEGs about once a second in `camera/samples/`. Each photo has a timestamp and detection status in `camera/frames.jsonl`. The session summary records the interval and number of photos saved. Use onboard telemetry to time short events such as a motor cutoff. The photos and raw logs stay in the local session folder.

### Onboard pulse check

Disconnect power and remove all four propellers. Secure the Crazyflie level on the stand with the tag visible. The test uses the same 500 ms onboard deadline as the hover demo. Type **props removed**, wait for **READY**, and press **T** once. Keep clear of the motor shafts. The tag should stay visible while the drone remains on its stand. **Q** requests an immediate stop.

```bash
python -B tools/aruco_hover_demo.py --bench liftoff --props-off --marker-mm 40
```

A pass requires the firmware to acknowledge the takeoff, log a deadline abort 500–502 ms after acceptance, and show an uninterrupted pulse at 10 ms sampling resolution. The runner checks for fresh zero PWM on all four outputs and a supervisor lock before sending any backup stop. Missing outcome telemetry triggers the laptop backup stop at 700 ms and fails the check. A tracking or height disagreement abort also fails this deadline check. The session summary includes the firmware's termination reason and pulse timings. The script relies on the operator to remove the propellers and place the drone on the stand. [Firmware details](#onboard-liftoff-firmware)

For the onboard pulse, **READY** means preflight can accept a **T** press. The runner can then wait up to 100 ms for a screened camera payload received less than 60 ms earlier. The cue shows **WAITING FOR FRESH FRAME** while it waits. A rejected observation, failed preflight check, lost motor-idle interlock, or expired wait cancels the request. Press **T** again after **READY** returns for a new attempt.

The onboard liftoff runner decodes JPEGs directly to grayscale and searches two threshold windows at half resolution before native-image corner refinement. It uses two OpenCV threads by default. Use `--opencv-threads 3` to reproduce the previous worker setting. The camera delivers screened poses directly to the runner before preview and recording work. Saved original JPEGs and exported video retain color. In `launch_telemetry.jsonl`, subtract `camera_pose_ready_s` from `host_s` on `aruco_sent` records to measure the time from pose completion to forwarding. [Camera speed and accuracy replays](../../docs/validation.md#ground-truth-and-reduced-resolution-experiments)

## Short ArUco-assisted hover demo

The experimental runner uses one Crazyradio connection to feed position and request takeoff, a two-second hold, and landing. Center the underside tag under the drone with the printed top toward the nose. Use a level, stable launch surface that exposes the tag to the upward-facing phone at launch and touchdown. Keep the phone level and fixed, clear the flight area, and close other radio clients.

Run from `aruco-positioning/` with the existing cflib host Python. Replace `CHOSEN_RISE_CM` with the measured rise above your launch surface, within the demo's 8–25 cm envelope. Use the actual marker width and pass `--uri` if the displayed default radio target differs from your configuration.

```bash
python -B tools/aruco_hover_demo.py --marker-mm 40 --rise-cm CHOSEN_RISE_CM
python -B tools/aruco_hover_demo.py --marker-mm 40 --rise-cm CHOSEN_RISE_CM --fly
```

The first command writes a plan offline. The flight command opens the dashboard. Type `ready` in the terminal to start preflight. The runner waits for a steady, level tag, then uses that pose as the local origin. It waits for external-position reception, a stable estimate, and a ready-to-fly supervisor. There is no preflight countdown or session duration limit while the camera and radio are working. If either connection fails, check the terminal for the error. When the dashboard shows **READY FOR TAKEOFF**, press **T** once in the terminal. Leave the terminal focused. With `--onboard-liftoff`, the same 100 ms wait for a fresh launch frame applies.

The dashboard shows the phone feed, tag outline, camera-relative XYZ, and tag orientation when available. Green means the frame passed the camera position checks. Amber means the tag was seen but that frame's position was withheld. The flight panel shows the estimated rise above launch, target rise, camera and radio status, and the current flight phase. Use `--no-cue-window` for the terminal-only mode.

After the planned ascent, the runner waits for at least 0.25 s of fresh, screened ArUco heights before starting the hover. The camera heights must stay within 4 cm of the target and span at most 2 cm. The onboard height must also be within 4 cm of the target, with vertical speed at most 8 cm/s and the supervisor reporting flight. A rejected frame or a gap of 0.2 s resets the height check. If tracking stays usable but height does not settle within the existing 0.8 s after ascent, the runner requests landing once flight has been observed.

`--faster-ascent` requests the same target rise over 2.0 s instead of the default 2.5 s. The Crazyflie still computes thrust from its onboard height estimate and the planned trajectory. The runner uses the selected duration when checking whether to begin the hold or fall back to landing. `summary.json` records `ascent_seconds`. The faster profile has only been checked offline. It may still slide and may overshoot the target height. [Bitcraze takeoff API](https://www.bitcraze.io/documentation/repository/crazyflie-lib-python/master/api/cflib/crazyflie/high_level_commander/#methods)

Add `--record-video` to save `camera/hover-video.mp4` in the session folder. The recorder saves phone images about ten times per second and encodes them with FFmpeg after the camera and radio close, including after a failed run. `summary.json` lists the takeoff request and stop times in video seconds when available, plus the onboard values and violated limits for an onboard-estimate stop. For a side view of the launch surface and drone, use a separate stationary camera. The phone recording shows the upward-facing tracking view. Keep raw footage local.

Add `--log-lift` to record detailed launch diagnostics, including after a failed run. The session saves three files.

- `lift_telemetry.csv` puts onboard estimated and target height, reported thrust, and all four motor PWM outputs in one radio sample, requested every 50 ms.
- `launch_telemetry.jsonl` adds onboard XYZ and X/Y targets, actual and commanded tilt, velocity, IMU, estimator variance, battery voltage, requested motor outputs, safety status, and timing. It records each ArUco position sent by the laptop with its source frame index. Use `seconds_from_takeoff` to line it up with the takeoff command, or `host_s` to line it up with the camera trace. Radio blocks have independent host-receipt timestamps. The pulse flag is requested every 10 ms when available. The other blocks use 50–500 ms intervals.
- `telemetry_inventory.json` lists every log field exposed by the installed firmware, which fields were selected, sample counts, and any missing fields or logging errors. Recording selected blocks keeps radio traffic below what a full firmware dump would require.

The props-off modes also support `--log-lift` for checking that the telemetry arrives. PWM indicates motor commands. Actual lift still needs a physical reference. [Bitcraze telemetry fields](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/api/logs/) · [Radio logging packet format](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/crtp/crtp_log/#log-data)

**Use Emergency stop in the dashboard or press Enter, Space, Esc, Q, or Ctrl+C in the terminal to request a latching motor cut.** Closing the dashboard during flight also cuts the motors. The automatic cut triggers after 0.5 s without screened position or a fresh onboard external-position reception. The onboard watchdog also covers a host or link failure. A cut in the air drops the drone. The orientation-checked sweep included a 0.97 s tracking gap near the bottom of its path. A gap of that length would trigger the cutoff. Normal completion waits for fresh supervisor telemetry showing that flight and the high-level trajectory have ended. The onboard watchdog can lock the supervisor after the program closes, so power-cycle before another run. [Bench results](../../docs/validation.md#aruco-cutoff-checks--2026-12-04) · [Bitcraze supervisor behavior](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/supervisor/)

The runner has fake-radio coverage and recorded motor output and cutoff observations. Saved frames show propellers attached in those sessions. For future motor tests, disconnect power and remove all four propellers before running the bench. Camera exposure age, marker-to-body offset, and powered hover remain unverified. The printed session contains the camera trace and a summary of position sends, phase reached, and any cutoff.

## Simulate direct thrust at liftoff

From `aruco-positioning/`, run the vertical-only model with system Python.

```bash
/usr/bin/python3 -B tools/aruco_hover_demo.py --simulate-direct-liftoff --rise-cm 8
```

The model uses a 500 ms default deadline and assumes 4.3 m/s² net upward acceleration at full thrust. In the nominal run, two fresh and agreeing frames confirm at least 1 cm of rise. The simulated height controller then settles to the target before the hold. The model omits pad friction and attitude and uses an immediate thrust handoff. The desktop C tests exercise the current ramp.

Use `--sim-frame-delay-ms` and `--sim-drop-frames` to exercise delayed delivery and tracking loss. The flags affect observations during boost. Use `--sim-pad-delay-ms` to delay motion and `--sim-boost-limit-ms` to alter only the simulation's deadline. Time options use 10 ms increments.

```bash
/usr/bin/python3 -B tools/aruco_hover_demo.py --simulate-direct-liftoff --rise-cm 8 --sim-frame-delay-ms 10
/usr/bin/python3 -B tools/aruco_hover_demo.py --simulate-direct-liftoff --rise-cm 8 --sim-frame-delay-ms 70
/usr/bin/python3 -B tools/aruco_hover_demo.py --simulate-direct-liftoff --rise-cm 8 --sim-drop-frames
```

`summary.json` records the model settings and the boost start, confirmation, boost end, and hover entry where observed. It reports boost-to-clearance and handoff-to-hover as separate intervals. The simulation opens no camera or radio and uses synthetic camera observations sampled every 10 ms. [Simulation evidence](../../docs/validation.md#bounded-aruco-liftoff)

## Onboard liftoff firmware

The source patch targets Bitcraze firmware 2026.08 on the brushed Crazyflie 2.1 with the PID controller. The firmware starts the deadline when it accepts a dedicated takeoff request and applies nominal full collective thrust when the onboard controller is ready. Attitude control, motor mixing, and the supervisor remain active. The deadline uses the drone's own clock. [Firmware source patch](../firmware/crazyflie-2026.08-liftoff.patch)

The firmware sets separate launch heights for the camera and onboard estimate. The runner requires a screened launch frame received less than 60 ms earlier. During boost, the firmware compares camera rise with onboard rise interpolated from 5 ms history samples. The camera payload's host receipt time relative to acknowledgement supplies a lower bound on the matching time. Exposure age and camera buffering remain unknown. The onboard estimate fuses earlier external-position updates.

Clearance requires two consecutive usable ArUco observations received after boost starts. The camera, matched onboard, and current onboard rises must each reach 1 cm, and the camera and matched onboard rises must agree within 1.2 cm. The runner rejects repeated JPEGs and frames from before acknowledgement. The firmware rejects old indexes, observations with at least 60 ms of conservative payload age, and matches that would require interpolating across a gap over 10 ms. Capture gaps reset the count. The maximum time without a usable observation during boost is 75 ms.

The firmware keeps full collective through the clearance check and until the controller has the new vertical reference. The 5 cm rise limit, 0.4 m/s upward-speed limit, 500 ms deadline, tracking, height agreement, pose and supervisor checks apply throughout this launch phase. The emergency stop takes precedence.

The new reference starts from the measured height and speed and brings the ascent to a stop at the requested height. After release, the adaptive collective starts from the applied command. Height error sets the desired vertical speed. The firmware compares that with filtered onboard vertical speed, easing collective down by up to 2,000 units/s when climbing too fast and adding up to 12,000 units/s when more lift is needed. It holds collective within the velocity deadband. The camera and fused estimate both inform the projected-height brake, which can reduce collective faster. An upward speed at the limit or continued climb more than 1 cm above the target gives the altitude PID priority.

ArUco continues feeding X/Y and height through the ascent and hold. The host requires position samples younger than 60 ms for these phases. The adaptive controller requires recent onboard external position and the active takeoff trajectory. It has a 5.5 s limit from request acceptance. A normal landing request blends from the applied collective to the landing PID over 250 ms. The existing settle check gates the hover hold.

Before preflight, the runner requires both `hlCommander.liftPulseApi=10` and `hlCommander.liftLimitMs=500`. The firmware reports the limit from the constant used for its cutoff. The `liftoff` section of `summary.json` records the camera launch height, the last comparison received, the terminal outcome, and the times from acceptance to boost start, confirmed clearance, and boost end. For a disagreement, `final_comparison_is_disagreement_decision` is true only when the comparison and cutoff have the same firmware timestamp. After a successful handoff, the summary records `clearance_to_boost_end_s` and bounds the handoff-to-hover interval using host request and acknowledgement times.

With `--log-lift`, `launch_telemetry.jsonl` records each distinct `liftoff_comparison` received from the firmware, including the frame index, comparison and matched times, receipt-age bound, exact operands and host receipt time. The `liftoff` block is requested every 10 ms. It records `stabilizer.liftPulse` for the full-thrust launch flag, `stabilizer.liftCmd` for the collective sent to motor mixing, `stabilizer.thrust` for the PID output, and the target height and vertical speed. The telemetry inventory records the configured `posCtlPid.thrustBase` when available.

The `stabilizer.liftMode` value identifies PID control (0), full-thrust launch (1), adaptive adjustment (2), protective braking (3), landing blend (4), or motor stop (5). Compare the applied collective samples in mode 2 against the 2,000 units/s downward limit, and use mode 3 to identify when braking took priority.

API 10 carries the indexed XYZ measurement and height-comparison timing in one packet during acknowledged takeoff and hold. The firmware checks age at packet dispatch and again before the Kalman position update. With `--log-lift`, `aruco_fused_index` identifies the latest timed frame seen in the 10 ms telemetry block. `aruco_receipt_age_ms` and `aruco_dispatch_to_fusion_ms` sum to a conservative estimate from host JPEG receipt to the onboard update. The timing excludes camera exposure and telemetered results can skip intermediate frames. Use the offline report to join forwarded frame IDs and summarize host timing, observed fusion timing, and sampled attitude response.

```bash
/usr/bin/python3 -B tools/review_aruco_latency.py --hover-session data/YOUR_RUN
```

The API 9 props-off check verified the 500 ms deadline at 500.172 ms. Powered runs have completed clearance and ended in supervisor locks during a tracking gap or sideways drift. Have an experienced adult supervise powered validation in a protected test area. [Props-off instructions](#onboard-pulse-check) · [API 9 sideways drift result](../../docs/validation.md#api-9-motor-lock-during-sideways-drift)

## Still required before takeoff

- Review the [recorded sweep and cutoff results](../../docs/validation.md#aruco-cutoff-checks--2026-12-04) for the conditions used during the tests.
- Align heading/gravity and handle marker-to-body offset, including attitude dependence. This bench deliberately feeds **marker center**, not a validated drone body position.
- Characterize source delay/buffering; the 200 ms host-age limit is not full sensor freshness or a validated flight threshold.
- Obtain separate readiness/authorization for a bounded hover, then small translations. External position reception alone does not establish autonomous navigation.

References: [external-position API](https://www.bitcraze.io/documentation/repository/crazyflie-lib-python/master/api/cflib/crazyflie/extpos/), [coordinate frame](https://www.bitcraze.io/documentation/system/platform/cf2-coordinate-system/), [supervisor stop/watchdog API](https://www.bitcraze.io/documentation/repository/crazyflie-lib-python/master/api/cflib/crazyflie/supervisor/).

## Upright-marker estimator bench

Add `--with-follower` to the command below for the [combined MVP bench](../../docs/model_driven_mvp.md#combined-follower-and-aruco-bench). It keeps the alignment stages and runs one simultaneous model and position phase with visual cues. Model proposals go to the log while diagnostic external positions go to the estimator. The original three phases remain available when the flag is omitted.

`tools/integrated_estimator_bench.py` checks mounting and movement signs with the **upright marker facing a fixed phone**. Two user-run sessions reached alignment. The latest alignment retry fix is software-tested and awaits physical retest. The runner supports all four propellers removed or the operator's **mixed-two-two** configuration with two motors electrically disconnected and the other two propellers removed. Confirm that every motor retaining a propeller is electrically disconnected. The older `external_position_bench.py --props-off` requires all four propellers removed.

With drone power disconnected, check the declared arrangement, secure the upright paper and keep other copies of ID 1 out of view. Close cfclient and all flight/control clients. Keep the phone fixed at the existing rear-main 1x settings, USB tether on and DroidCam foreground. Use the close camera-visible area. This is a hand-carried estimator bench, not flight.

From `aruco-positioning/`, run yourself:

```bash
python -B tools/integrated_estimator_bench.py \
  --bench-radio --uri radio://YOUR_CONFIRMED_URI \
  --motor-safety props-removed --configure-ekf
```

Replace the URI with the one checked in cfclient. Pass `--motor-safety mixed-two-two` if that matches your actual setup. Activate the [cflib host environment](../../aideck-person-following/README.md#check-the-packaged-application) first. Camera processing runs separately through `/usr/bin/python3`. Without `--bench-radio`, the runner writes a plan and summary without opening hardware or starting a subprocess.

1. Confirm `disabled` for the exact motor/propeller arrangement with power off. Choose FORWARD as the drone's initial nose direction; place it level at close START, then power it only when the runner instructs. Type `ready` once to begin the sequence. Subsequent routine stages automatically start after a **10-second preparation countdown**; return to START during the countdown and wait for the action cue before moving. The large, high-contrast window shows the countdown and next action. F11 toggles fullscreen; Escape/Q/closing the window stops further feeding. One separate typed `aligned` confirmation remains before sending positions. Per-test notes no longer block automatic progress; notes are requested at the end. `--stage-delay N` accepts 5–60 s; `--manual-stages` restores repeated prompts; `--no-cue-window` explicitly selects terminal-only output.
2. Connect radio and log `stateEstimate.x/y/z` (and attitude where available). No external-position packets yet. `--configure-ekf` explicitly allows selection `stabilizer.estimator=2` if needed and later reset `kalman.resetEstimation=1/0` at START. No other parameters are written. Without this flag, a non-EKF estimator stops the run. The diagnostic origin/heading assumes `kalman.initialX/Y/Z/initialYaw` are zero; nonzero or missing values stop the run rather than being overwritten.
3. Start one continuous 900 s maximum camera stream within this integration session. Thresholds and provisional calibration are unchanged; refinement explicitly uses `scale-aware-v2`. Up to one original JPEG per five seconds is saved locally.
4. Collect stationary endpoint samples at START, UP, FORWARD, LEFT. For each direction, return to START during the automatic ten-second countdown and keep the original heading/level attitude. **At zero, HOLD START while a fresh stable baseline is measured; do not move just because the countdown ended.** At **MOVE ... THEN HOLD**, move about a hand-span in the requested direction, then STOP and HOLD the endpoint until **ACCEPTED**. Do not return to START before acceptance. The initial origin instead shows **HOLD STILL**. Baseline and endpoint both use the same full two-second stable-window screen. A local baseline must be within 0.10 model-m of the first START (explicit new diagnostic return-region check); displacement for that direction is endpoint minus its own baseline. The existing minimum 0.08 model-m displacement from the local START prevents sampling before you move. LEFT is relative to initial nose-forward, not image-left. FORWARD and LEFT should stay at the height of their local START. No ruler is needed; no external positions are sent during alignment.
5. Fit Z from UP, X from FORWARD projected perpendicular to Z, Y=Z cross X. An independent LEFT measurement checks handedness. Diagnostic screens: at least 12 consecutive fresh accepted samples spanning 2 s per endpoint, maximum radius 0.03 model-m, direction shifts at least 0.08 model-m, absolute UP/FORWARD unit dot <=0.25 (75.5–104.5deg), LEFT within20deg of +Y. FORWARD is checked immediately against UP, and LEFT immediately against the frame. A geometry failure shows the measured angle and repeats just that direction/baseline. The sampler slides the full two-second window as older motion ages out, and resets it on quality rejection/gaps; it does not discard outliers inside the window or relax its radius. Window timeout or geometry failure in automatic mode gives another10s countdown, up to three total attempts before stopping. Manual mode instead offers typed `retry`. Attempts, local baselines, sample-window radii/times/capture indices and failure reasons are saved in `alignment_samples.jsonl` and the summary. The first START remains the feed origin; local baselines are used for direction vectors only. These are explicit **manual bench alignment screens**, not validated physical tolerances or flight calibration. Phone/heading movement invalidates the setup. The candidate starts `alignment_confirmed:false`; only typed `aligned` confirms the observed directions for this diagnostic, never for flight.
6. Return to START during each countdown and run three automatic 30 s feeding tests, following the **large visual action cues**. Stationary: hold still throughout. Hand movement: hold 0–5 s; UP/back 5–10 s; FORWARD/back 10–15 s; LEFT/back 15–20 s; hold afterward. Cover/recovery: **SHOW** at start, **COVER** at 5 s, **UNCOVER** at 12 s, hold afterward. The cues use per-test time, not the continuous camera-preview clock. Each test shows **FINISHED / Feed OFF** for 2 s before the next 10 s preparation countdown. Record actual timing or deviations in the final notes; printed cues do not prove the operator followed them. Keep the drone level/heading fixed; attitude-dependent marker/body offset is not handled.

Feeding pauses during every prompt/countdown and between tests. Live feeding skips queued frames, recomputes host freshness, rejects quality failures, gaps, duplicates and positions outside +/-0.75 model-m from START, and never resends a last valid position. Radio/log loss, stale/nonfinite onboard position or camera exit stops the feed. The terminal shows sent/blocked counts and current onboard position each second; a missing camera frame produces no packet. `q` plus Enter in the terminal or Ctrl+C stops the session; Q in the preview ends the camera and thus the feed. These are bench controls, **not a flight emergency-stop/watchdog implementation**. If externally observed movement disagrees with the estimated movement, stop and preserve the logs.

The session folder retains `estimator.jsonl`, `events.jsonl`, camera frames/summary/sparse samples, alignment attempt/window diagnostics, points/candidate/confirmed diagnostic transform, parameter-write history and per-test notes/counts. Raw data remain private. "Completed pending offline review" means the protocol finished, not that estimator accuracy, recovery or flight readiness passed. During intentional marker loss the onboard estimator may predict/drift; withholding packets does not freeze its estimate. Marker center, source exposure age and body offset remain unvalidated. Review the supplied session before deciding the next step toward a hover.

First attempt (2026-11-17): radio logging worked (624 onboard samples), START alignment passed, but UP failed before any external positions were sent. The operator moved after the countdown; the first sampler incorrectly aborted on the first variable two-second window rather than waiting for settling within its deadline. The rolling-window/retry fix above is software-tested; physical retest pending. [Aggregate evidence and original source hashes](../../docs/evidence/integration_attempt_20261117.json). This is physical radio/logging evidence, not validated ArUco fusion.

Second attempt (2026-11-17): 784 onboard samples,689/694 camera frames XYZ-eligible and four accepted endpoints, but initial-origin UP/FORWARD angle73.8337deg failed the unchanged abs-dot<=0.25 check before sending any positions. The operator confirmed START/heading return; estimated pre-cue starts differed from the first origin. This does not independently identify placement error versus vision bias. Fresh local START sampling and immediate same-direction geometry retries are now software-tested; the old session's transform is not approved and no fusion/flight pass is claimed. [Aggregate evidence and hashes](../../docs/evidence/integration_directions_20261117.json).

## Measure camera-to-estimator latency

Use the integrated bench in timing mode for a continuous vertical sweep. Fix the phone straight up for the underside tag and keep the drone level at the original heading throughout alignment and the sweep. Measure the printed black square. Choose a starting position and a range where you can keep the tag in view.

Remove all four propellers, then run this yourself from `aruco-positioning/` in the cflib host environment. Replace the radio URI and marker size with your actual values.

```bash
python -B tools/integrated_estimator_bench.py --bench-radio --latency-log \
  --uri radio://YOUR_CONFIRMED_URI --motor-safety props-removed --configure-ekf \
  --marker-mm 40 --corner-mode fast
```

Follow the usual alignment and confirm the displayed directions. When **SWEEP UP AND DOWN** appears, move continuously through your chosen range. The camera log records the received JPEG and ready pose, and the bridge records the submission of each external-position update. Where firmware exposes `locSrv.z`, the requested 50 ms telemetry log samples the last external input alongside `stateEstimate.z`. Radio submission is host-side. Onboard telemetry times include log sampling and the return link. [Bitcraze localization log variables](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/api/logs/#locsrv)

For an independent movement reference, open the clock in a second terminal. Film the tag, a ruler, and the clock with another camera. Afterward, pick clearly visible crossings anywhere in the sweep and record the clock time, direction (`up` or `down`), and measured height relative to START in a CSV with header `host_s,direction,height_cm`. The clock display and reference video add timing uncertainty.

```bash
/usr/bin/python3 -B tools/review_aruco_latency.py --show-clock
/usr/bin/python3 -B tools/review_aruco_latency.py --session data/YOUR_RUN \
  --reference /path/to/crossings.csv
```

The review prints host timing percentiles and observed times from each annotated crossing to the forwarded pose, host send call, and onboard telemetry crossing. Each result includes the time between the last sample on one side and the first sample on the other. Omit `--reference` for the host timing alone. This diagnostic ends at estimator telemetry.

## Implemented

`webcam_bench/extpos_bridge.py` converts quality-accepted marker-center XYZ using a supplied camera/world transform, rejects stale/future/duplicate/rejected/gapped/out-of-bounds samples, and calls an injected diagnostic position sink. It never holds the last pose through rejection. All flight-eligibility flags remain false.

`tools/external_position_bench.py` defaults to offline replay. Its explicit radio mode opens one Crazyradio connection, sends diagnostic `cf.extpos.send_extpos(x,y,z)` packets and logs `stateEstimate.x/y/z`. It sends no arming, takeoff, motor, movement, firmware or parameter-write commands. It requires EKF already selected (`stabilizer.estimator=2`) and otherwise stops; it does not reset/configure the estimator.

Live mode tails only complete new lines appended after connection. Saved historical frames are never replayed to the aircraft, and every delivered frame is rechecked against the current host monotonic clock. Exposure age remains unknown.

## Earlier individual tools (optional)

### Standalone unpowered mounted-marker camera check

The operator reports an upright marker facing the phone, two motors disconnected and the other two propellers removed. This is an operator report, not an inspected all-propellers-removed configuration. Keep the battery disconnected and no USB/other power to the drone for this camera-only check; it does not use the radio bench or its `--props-off` flag.

From `aruco-positioning/`, run this yourself:

```bash
/usr/bin/python3 -B tools/mounted_axis_check.py
```

Keep the phone fixed at its existing lens/settings and use a close, fully visible marker position. Choose a room-forward direction and use the same level drone heading and START marker position before every clip. The runner records mounting/forward notes, requires `unpowered` before proceeding, then separately waits for `ready` and a five-second countdown before **each** 20-second clip:

| Clip | Hand movement |
| --- | --- |
| `still` | Hold level at START throughout |
| `world_up` | Hold START 0–5 s; move straight up during 5–10 s; hold endpoint 10–20 s |
| `world_forward` | Same timing, horizontally along your chosen forward |
| `world_left` | Same timing, horizontally left relative to chosen forward, not image-left |
| `tilt_rotation` | Hold level 0–5 s, gentle tilt/rotation, return level for last 5 s |

Preview elapsed time begins when the stream starts, after the countdown. Reset between clips while the script waits. Report actual timing or departures in the per-clip notes and send the printed session folder afterward. No ruler is needed. Thresholds remain unchanged and corner refinement explicitly remains `scale-aware-v2`. A fresh stream/quality history starts per clip. This is a visibility/direction check, **not** metric accuracy, a confirmed transform or estimator validation; no alignment config is generated or enabled. `--plan-only` writes the protocol without prompts, camera/GUI or subprocesses.

### Older low-level radio runner (all propellers removed)

1. Physically remove **all four propellers**; review marker attachment, rigidity and clearances. Confirm readiness for the actual session. No simultaneous flight/control clients.
2. Recheck tracking in the actual close-range mounted configuration; historical close measurements are not a mounting validation.
3. Check camera axes against room up and chosen heading. Images previously appeared sideways: **do not assume** an axis swap. Choose an initial marker position as the diagnostic origin; no precise camera-to-medium range is required.
4. Copy `config/extpos_bench_template.json` into an ignored local data folder. Enter physically checked origin/rotation/bounds and alignment notes. The template intentionally has `alignment_confirmed:false` and is refused before connecting. Changing that flag alone does not establish alignment.
5. Use a cflib 0.1.34 host environment and confirm the estimator selection beforehand. The AI-Deck `requirements_host.txt` describes the existing host dependencies. Software tests install nothing and open no hardware connection.

Offline invocation, after supplying a valid diagnostic transform:

```bash
python -B tools/external_position_bench.py \
  --frames data/YOUR_CAPTURE/frames.jsonl \
  --transform data/YOUR_CHECKED_TRANSFORM.json \
  --output data/extpos-replay-NEW
```

A separately readied radio bench additionally requires **all** of `--bench-radio --props-off --uri radio://YOUR_CONFIRMED_URI`, an interactive terminal, and typed `ready` followed by a five-second countdown. Input must be an actively growing same-host camera log; old data is not sent. The tool starts no camera. `q` plus Enter or Ctrl+C ends this feed; **it is not an integrated flight emergency stop**.
