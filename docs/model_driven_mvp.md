# Model-driven following MVP and bench guides

The trained `plain_follow` network must run on the drone's AI Deck. Its observations initiate following motion. A fixed iPhone tracks an ArUco marker on the drone, supplying the missing external position information. The person needs no marker. No new hardware is assumed.

## Division of responsibility

- **Intent:** Himax camera → on-chip crop/resize → GAP8 trained model → 14 signed outputs → existing deterministic follower decoder. Its actions are approach, back away, turn, distance hold and target absent. Apparent size is not metric person distance.
- **State:** iPhone → USB tether MJPEG → calibrated drone-marker XYZ → aligned room coordinates/body offset → Crazyradio external-position packets → onboard estimator with inertial measurements.
- **Execution, still to implement:** a single command owner combines model intent with valid localization and sends bounded setpoints through the same radio connection. The onboard flight controller handles stabilization; altitude control and emergency overrides remain conventional control functions. Normal following intent must not originate from an ArUco person tracker or a separate laptop recognition model.

For this MVP the laptop may decode/relay GAP8 outputs and provide position assistance. Fully onboard decoding/command routing would be a separate firmware change. Following is AI-Deck-driven and laptop-assisted; laptop-independent flight is not claimed.

## Implemented paths

1. Existing checkpoint/application integrity passed; portable camera preprocessing remains byte-exact on 13 synthetic fixtures. Generated model code, weights and the original working projects were preserved.
2. Built an optional continuous board-camera image using the existing pinned SDK and ReadFS startup workaround. It sends tensors for every inference and raw/staged image pairs at IDs 1,11,21,... . The original 120-frame/full-image build remains the default. Fewer bytes may improve cadence; no physical speedup is measured yet.
3. Added a receive-only monitor and pure expiring proposal policy. Only new GAP8 tensors can supply intent. The monitor consumes the newest pending result, clamps illustrative forward/backward speed to 0.06 m/s and yaw rate to 10 deg/s, and outputs zero proposals on missing/expired results. Duplicate/backward IDs, invalid data/clock and transport failures stop the diagnostic session. Sampling does not renew a model result.
4. Added software tests, built the board image and ran golden GVSOC inference. These are software/build/simulation results, not a new physical deployment or flight result. Aggregate evidence is in [model_runtime_20261201.json](evidence/model_runtime_20261201.json).

The default 0.35 s proposal lease uses **host result receipt**, not exposure time. It is checked on the monitor's 20 Hz sampling loop; it is not a hard real-time motor cutoff. At the historical 0.81 results/s, proposals can expire between every inference. Unknown source buffering is unresolved. All outputs remain `proposed_only:true`, `valid_for_control:false`, `sensor_age_known:false`. The monitor does not send stop packets or any motor commands.

## Stationary height check

For radio benches, activate the [cflib host environment](../aideck-person-following/README.md#check-the-packaged-application). Run the commands from the indicated pipeline directory and use the URI checked in cfclient. The [upward-facing ArUco height test](../aruco-positioning/docs/camera_benches.md#upward-facing-aruco-height-test) is a separate camera-only procedure.

The read-only height bench combines a one-minute stationary drift check, a height change, and a return to the exact starting spot. The report compares the first and last 10 seconds of the stationary hold, then reports the rise, return offset, and spread during each hold. The drone stays on supports with the motors off.

Before powering up, remove all four propellers, plug in Crazyradio, and close other radio clients. Set up two stable, level supports away from fans or vents and mark the exact spot on the lower support. Run the command from `aideck-person-following`. Take as long as you need to prepare at the first `ready` prompt.

```bash
python -B tools/hover_height_bench.py \
  --bench-radio --props-off --uri radio://YOUR_CONFIRMED_URI \
  --output "data/hover-height-$(date +%Y%m%d-%H%M%S)"
```

1. **LOW:** Leave the drone where it is. It settles for 15 seconds, then records for 60 seconds without handling.
2. **HIGH:** Move it by hand only when `MOVE NOW` appears. You have 20 seconds to set it down and take your hands off. It settles for 10 seconds, then records for 20 seconds.
3. **RETURN:** At the next `MOVE NOW`, repeat that timing to return the drone to the exact marked spot.

For unlimited time at each move, add `--manual-stages`. In that mode, the script tells you where to put the drone and waits until you type `ready` before the settling countdown. Add `--rise-m` with the measured support gap in metres if you know it. Share the printed results folder and mention any movement during `HOLD STILL`. The script uses Crazyradio for telemetry and sends no motor commands.

## Onboard yaw intent bench

The pilot-assisted flight milestone has an onboard telemetry checkpoint. The GAP8 takes a live camera frame, runs `plain_follow` and chooses the signed yaw intent. It sends the result via CPX to the STM32 console. The laptop displays and logs those records via Crazyradio. The console path exercises transport to the flight controller without calling its commander. No ArUco camera or AI Deck Wi-Fi connection is needed.

An adult operator can run this with all four propellers removed. Close other Crazyradio clients and keep a regular PFV1 camera image for restoration. Build the separate diagnostic from `aideck-person-following/` with the local pinned SDK:

```bash
/usr/bin/python3 -B tools/build_aideck_plain_follow.py \
  --mode camera --platform board --camera-yaw-bench --camera-max-frames 0 \
  --output data/builds/onboard-yaw-NEW
```

Use the actual build directory and confirmed radio URI below. Run the flash and capture from the cflib host environment. After a successful GAP8 flash, power-cycle before capturing. If the flash times out or stalls, inspect the console after restarting before retrying.

```bash
uri=radio://YOUR_CONFIRMED_URI
cfloader flash data/builds/onboard-yaw-NEW/target.board.devices.flash.img \
  deck-bcAI:gap8-fw -w "$uri"
```

```bash
python -B tools/capture_aideck_console.py --mode yaw --props-off \
  --uri "$uri" --timeout 60 --log "data/onboard-yaw-$(date +%Y%m%d-%H%M%S)/console.log"
```

When recording starts, spend several seconds in each position with your body clearly in view. Walk left, center, right, then completely out of view. Repeat. The JSON beside the console log records frame IDs, receive times, inference times and counts for both signs, center and target absent. Look for advancing IDs, both signs, center and absent with zero yaw, and no long gaps. Host receive times measure delivery cadence. They give no direct measurement of scene age. The archived PFV1 image at `data/builds/continuous-camera-20261201/target.board.devices.flash.img` is a locally built fallback for returning to Wi-Fi camera telemetry using the same GAP8-only flash command.

The remaining flight work is to validate direction and timing on the aircraft and then connect a pilot-controlled yaw override to the STM32 input path. That step needs a manual flight setup with verified takeover and stop. This checkpoint leaves the flight controller and its flight settings untouched. [Bitcraze CPX routing](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/cpx/)

## Yaw-only pilot assist bench

Use a desktop session with Pygame installed in the Python environment running the bench.

For an adult pilot to check the laptop keyboard and emergency stop on the radio link, use `--manual-only --bench-radio --props-off`. Keep all four propellers removed and close other radio clients. This mode opens the keyboard window without either camera stream. Use WASD for tilt, Q/E for yaw, and Enter for the supervisor cut. Up and Down display simulated thrust. Every radio command carries zero thrust. The result folder records the keyboard inputs and whether the supervisor locked.

Add `--motor-check` to that manual radio command to check motor response with all four propellers still removed. Put the aircraft level on a stable surface, keep hands and loose items clear, and use the window in focus. Up and Down adjust the low thrust request. Each fresh hold of Space sends up to half a second of low thrust with neutral steering. Release Space to stop the pulse early. Enter sends the latching emergency cut. The report records the peak thrust sent and supervisor lock state. The bench checks that altitude and position modes are off so the firmware treats the thrust field as raw thrust. Spin and motor speed need to be observed on the hardware.

**Bench result:** Enter changed the supervisor from unlocked to locked after 749 zero-thrust setpoints. The latest run verified both yaw signs with saved model inputs. Eight model predictions supplied yaw on 83 of 1,353 zero-thrust ticks. The supervisor locked when the timer ended. [Enter stop](evidence/yaw_bench_20261201.json) · [Both yaw directions](evidence/yaw_both_directions_20261201.json).

In this bench, the laptop hosts the controls and sends setpoints over Crazyradio. The AI Deck still supplies person direction. The assist changes yaw while Space is held and a fresh turn prediction is available. The pilot supplies roll, pitch and thrust. Manual yaw takes priority. Enter latches the cut in the same process that sends setpoints. Losing window focus also latches a cut. The Crazyflie supervisor locks on receipt of a stop, which stops the motors and requires a reboot. [Bitcraze supervisor documentation](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/supervisor/#emergency-stops)

Run the bench from `aideck-person-following` with the existing host Python:

```bash
python -B tools/yaw_assist_bench.py \
  --output "data/yaw-bench-$(date +%Y%m%d-%H%M%S)"
```

The default rehearses the controls using synthetic predictions and a simulated transport. Hold Space and tap `1` or `2` for model yaw. Press `0` for target loss. Use Q or E to override yaw, WASD for pitch and roll, and Up or Down to adjust simulated thrust. Press Enter to end the run. This exercise displays setpoints and does not simulate aircraft dynamics.

Add `--bench-radio --props-off --uri radio://YOUR_CONFIRMED_URI` once all four propellers are physically removed and the Crazyflie is idle and level. The bench accepts the normal auto-armed state on brushed Crazyflie firmware. Close cfclient and other AI Deck clients. The prompts cover when to power up and join the AI Deck Wi-Fi. Radio mode receives live deck predictions and sends zero thrust on every tick. Keep the bench window focused and Enter within reach. Press Enter and check `summary.json` for `stop_reason` equal to `keyboard Enter` and `locked_after` equal to `true`. Share the output folder for review. If you are the person in view, have someone at the laptop hold Space and exercise the stop, or position the laptop where you can reach it while in view.

For the framing check, power-cycle after a supervisor lock. Add `--save-inputs` and hold Space while a well-lit person stands off-center on one side for six seconds and then on the other side for six seconds. Keep the drone still and the person clear of the image edges. The optional 128×128 PNGs use the same frame IDs as the predictions and stay in the local `model_inputs` folder.

The current pilot input plan is laptop keyboard only. Add `--practice --seconds 120` to the command above for an offline exercise. Use Up and Down to vary simulated thrust and WASD to correct drift. Try to hover near 0.5 m and land inside the marked ring. R resets the virtual drone, and Enter ends the session. Hold Space and tap 1 or 2 to practice taking over a turn with Q or E. The trainer uses ideal attitude response and simplified motion. Its throttle scale is for practice. The hardware bench still sends zero thrust. A first real flight needs an experienced adult pilot who can maintain a manual hover and take over from assist.

## Follow mode in the ArUco hover runner

`aruco-positioning/tools/aruco_hover_demo.py --follow` connects the AI-Deck stream to the hover runner that completed a 10 s hold at 40 cm on 2026-12-07. The runner stays the single command owner. It opens the deck stream after the radio, estimator and flight parameters are set up, and before takeoff. If the deck is unreachable, the run stops before the motors start.

- `--follow log`: hover normally and record every proposal. The aircraft never moves because of the model.
- `--follow yaw`: during the hold, each new GAP8 result may turn the heading. The turn is the result's capped yaw rate (at most 10 deg/s) for 1 s, flown as one relative high-level trajectory that keeps position and height. A result is used at most once, and only while it is younger than the 0.35 s proposal lease and the latest ArUco frame was accepted and sent. Target absent, distance hold, stale results, rejected camera frames and a deck stream that stops for 5 s all leave the heading unchanged. The commanded heading is clamped to ±75°, and the host heading cut widens from ±30° to ±90° only in this mode.

Forward and backward proposals are logged, never flown. At a 40 cm rise the upward ArUco camera covers about ±22 cm, so translation toward a person would leave the positioning area. Landing keeps the current heading. Image left maps to a positive (left, counter-clockwise) turn. The props-off yaw bench checked the image side; on the 2026-12-07 yaw flight, the user observed the drone turning toward the person.

`summary.json` gains a `follow` section with the model results, the results that coincided with a current position, the turns sent, the total degrees and the final heading target. `launch_telemetry.jsonl` records `follow` rows whenever the frame or gate state changes, and a `follow_turn` row for each turn sent. The deck reader writes its raw `results.jsonl`, route and Wi-Fi power-save state under `follower/`. Software tests cover the turn sign, one turn per result, the heading clamp, stale and rejected inputs, log mode and the wider heading cut. The first yaw-follow flight completed on 2026-12-07. [Validation](validation.md#api-12-hover-and-first-ai-deck-yaw-follow--2026-12-07) · [Runbook](follow_flight.md)

**Window and saved frames.** With `--follow`, the cue window adds an **AI deck camera** column: the 128×128 model input with the person's column shaded, the model's proposal, and what the runner did with it. Every result's raw 324×244 image and model input are saved to `follower/deck_frames.bin`, with an index in `deck_frames.jsonl`, for review with `tools/export_deck_frames.py`. The deck reader only hands images over, without waiting. A separate thread at nice 19 does all disk and image work, and drops frames rather than slow anything else; the count is in `follower/summary.json` under `deck_images`. On the bench the hand-off took about 60 µs, and the background work under 1 ms per result. [Runbook: review](follow_flight.md#review)

<a id="next-physical-checkpoint-combined-follower-and-aruco-bench"></a>

## Combined follower and ArUco bench

Use the [propulsion-disabled estimator command](../aruco-positioning/docs/estimator_bench.md#upright-marker-estimator-bench) with `--with-follower`. Fix the iPhone on USB tethering with DroidCam open and the upright 80 mm marker facing it. For the AI-Deck stream, connect the laptop’s Wi-Fi to **WiFi streaming example**, check power saving, and close other stream clients. If needed, set `--follower-interface` to the interface connected to the deck.

Follow the [alignment cues](../aruco-positioning/docs/estimator_bench.md). After the alignment confirmation, this mode runs a single 30-second test in place of the three ArUco-only phases. Set the drone down securely at START. Enter the AI Deck camera’s view, cover and uncover only the drone marker on cue, then step fully out of the AI Deck view. A helper can cover the marker while you stay in view. If you are alone, prioritize the cover and recovery cues and report when you were out of view.

The runner sends accepted position updates to the onboard estimator. It logs movement proposals to `combined_proposals.jsonl`, alongside the estimator and raw model logs. A proposal can be nonzero only while its model result is current and a current position sample has been sent. Rejected position rows clear that gate immediately. Both inputs still use host receipt time. No motor commands are sent. Share the printed session folder so we can check estimator response, overlap, dropout suppression and recovery. A passed bench gives us evidence for the hover step. The bounded flight command path and integrated emergency stop still need verification before takeoff.

<a id="earlier-follower-only-checkpoint"></a>

## Follower-only streaming bench

The [streaming results](validation.md#follower-visibility-follow-up--2026-12-01) summarize the stall investigation and framing retries. The monitor now fails after five seconds without a new result and records the receiver state. It records the host Wi-Fi power-saving setting before opening TCP.

This first capture can use the currently installed historical model camera image; no reflash is required merely to try it. The phone-position stream need not be running for this isolated follower check. Keep iPhone USB tethering available for internet while laptop Wi-Fi is connected to the deck's existing AP. Do not run a second AI Deck TCP client or cfclient.

Keep laptop Wi-Fi power saving off after connecting to the deck AP. If it has been restored, disable it from a user terminal:

```bash
interface=wlp0s20f3  # Replace with the deck Wi-Fi interface from iw dev.
sudo iw dev "$interface" set power_save off
iw dev "$interface" get power_save
```

Check for `Power save: off` after reconnecting and before typing `ready`. Leave propulsion disabled. Set up in daylight or a well-lit room, with light on the front of the person and an unobstructed view. Hold still in the center for about six seconds at each of three distances, starting farther away and moving straight toward the camera. Keep your body in the square center crop. Step fully out of view and leave the frame empty for at least five seconds before the timer ends. The three stationary views help check whether the model moves from approach to hold to back away. The empty view checks whether motion proposals stop on target loss.

From the repository's `aideck-person-following/` directory:

```bash
/usr/bin/python3 -B tools/monitor_aideck_follow.py \
  --receive-only --motor-safety props-removed --interface "$interface" \
  --seconds 30 --save-images \
  --output "data/model-runtime-$(date +%Y%m%d-%H%M%S)"
```

`mixed-two-two` means two motors electrically disconnected and the **other two** propellers removed. Every motor retaining a propeller must be disconnected. If using the mixed arrangement, pass `--motor-safety mixed-two-two` instead. The script requires `disabled` with power off, then tells the operator to power the stationary drone, connect laptop Wi-Fi to `WiFi streaming example` and type `ready`. It checks/binds the direct Wi-Fi route before opening the stream. This is user-run, with no radio or aircraft control connection.

Follow the distance holds and empty interval above. **Ctrl+C ends the receive-only capture and logs a stopped final proposal.** Send the output folder for offline review.

Inspect `summary.json`, `results.jsonl`, `records.jsonl`, `proposals.jsonl` and any sampled PNGs. The receive cadence, eligible intent duty cycle, target-absent outputs, transport failures and expiry intervals matter. A successful capture does not establish detector accuracy or physical flight readiness. The old firmware's 120-frame lifetime remains until a new image is deliberately installed.

## Continuous image, built but not installed

Local image: `aideck-person-following/data/builds/continuous-camera-20261201/target.board.devices.flash.img`. Build metadata and exact hashes are beside it in `build.json`. This image has **not** been flashed. It is an application update, not a bootloader recovery or an ESP32/base-firmware upgrade. Do not write it at address zero through JTAG; the legacy deck updater has its own application-image convention. A future user-run installation needs a reviewed GAP8-only updater, readiness confirmation and postflash verification; none was run in this checkpoint.

Rebuild offline from `aideck-person-following/` with an available local pinned SDK image:

```bash
/usr/bin/python3 -B tools/build_aideck_plain_follow.py \
  --mode camera --platform board \
  --camera-max-frames 0 --camera-image-every 10 \
  --output data/builds/continuous-camera-NEW
```

After deliberate installation, use a fresh monitor capture of about 240 s to check sustained IDs beyond 120, per-inference timing, sampled preprocessing and gaps. New continuous firmware is not needed for the first 60 s baseline check, provided the existing application starts and still has frames available. A cold power-up starts a fresh diagnostic sequence.

## Combined pipeline status

- **AI-Deck** recorded physical inference, stream cadence, and props-off yaw telemetry. The continuous camera firmware was built locally and remains uninstalled.
- **ArUco** recorded onboard XYZ response and observed zero motor output and a supervisor lock for all three cutoff triggers. Saved frames show propellers attached in those bench sessions. The experimental hover runner uses this position feed and its stop logic. Powered hover, absolute position accuracy, and camera-to-estimator delay remain unmeasured. [ArUco bench results](validation.md#aruco-cutoff-checks--2026-12-04)
- **Combined bench** exercises both streams without executing follower proposals. Its gates have offline coverage. A physical combined bench run and model-driven flight remain pending. [Combined bench preparation](validation.md#combined-model-and-aruco-bench-preparation--2026-12-01)
