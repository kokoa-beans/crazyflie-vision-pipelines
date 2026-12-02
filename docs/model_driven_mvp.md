# Model-driven following MVP — 2026-12-01

The trained `plain_follow` network must run on the drone's AI Deck. Its observations initiate following motion. A fixed iPhone tracks an ArUco marker on the drone, supplying the missing external position information. The person needs no marker. No new hardware is assumed.

## Division of responsibility

- **Intent:** Himax camera → on-chip crop/resize → GAP8 trained model → 14 signed outputs → existing deterministic follower decoder. Its actions are approach, back away, turn, distance hold and target absent. Apparent size is not metric person distance.
- **State:** iPhone → USB tether MJPEG → calibrated drone-marker XYZ → aligned room coordinates/body offset → Crazyradio external-position packets → onboard estimator with inertial measurements.
- **Execution, still to implement:** a single command owner combines model intent with valid localization and sends bounded setpoints through the same radio connection. The onboard flight controller handles stabilization; altitude control and emergency overrides remain conventional control functions. Normal following intent must not originate from an ArUco person tracker or a separate laptop recognition model.

For this MVP the laptop may decode/relay GAP8 outputs and provide position assistance. Fully onboard decoding/command routing would be a separate firmware change. Following is AI-Deck-driven and laptop-assisted; laptop-independent flight is not claimed.

## Implemented in this checkpoint

1. Existing checkpoint/application integrity passed; portable camera preprocessing remains byte-exact on 13 synthetic fixtures. Generated model code, weights and the original working projects were preserved.
2. Built an optional continuous board-camera image using the existing pinned SDK and ReadFS startup workaround. It sends tensors for every inference and raw/staged image pairs at IDs 1,11,21,... . The original 120-frame/full-image build remains the default. Fewer bytes may improve cadence; no physical speedup is measured yet.
3. Added a receive-only monitor and pure expiring proposal policy. Only new GAP8 tensors can supply intent. The monitor consumes the newest pending result, clamps illustrative forward/backward speed to 0.06 m/s and yaw rate to 10 deg/s, and outputs zero proposals on missing/expired results. Duplicate/backward IDs, invalid data/clock and transport failures stop the diagnostic session. Sampling does not renew a model result.
4. Added software tests, built the board image and ran golden GVSOC inference. These are software/build/simulation results, not a new physical deployment or flight result. Aggregate evidence is in [model_runtime_20261201.json](evidence/model_runtime_20261201.json).

The default 0.35 s proposal lease uses **host result receipt**, not exposure time. It is checked on the monitor's 20 Hz sampling loop; it is not a hard real-time motor cutoff. At the historical 0.81 results/s, proposals can expire between every inference. Unknown source buffering is unresolved. All outputs remain `proposed_only:true`, `valid_for_control:false`, `sensor_age_known:false`. The monitor does not send stop packets or any motor commands.

## Next physical checkpoint: existing follower, propulsion disabled

**Review update:** the two first 60 s captures received only 7/2 predictions, then went silent for 51.3/57.6 s. They failed sustained-stream review despite the old timer-completion labels. All nine predictions were target absent; framing/lighting and the very small sample prevent a detection-accuracy conclusion. The newer run stayed powered and Wi-Fi-connected per operator confirmation. The host's Wi-Fi power saving was ON at later inspection. This is a hypothesis for the stalls, not a proven cause. [Aggregate review](evidence/model_runtime_stalls_20261201.json).

The subsequent 30 s retry started with power saving verified off. It received all 24 consecutive predictions through frame 24, with frame 25 in progress at the scheduled stop. Visibility was positive on two frames and led to two turn proposals. The other 22 outputs were target absent despite clear person presence in several model inputs. The original floating-point checkpoint marked four of the same 24 inputs visible. Recognition in brighter conditions is the next bench check, and repeat streaming reliability remains open. [Retry evidence](evidence/model_runtime_retry_20261201.json).

The host now fails after `--no-result-timeout 5` seconds without a result and captures the receiver's partial-read/record state. It reads the Wi-Fi power-saving state into `wifi_power_save.json`; this is evidence only and never changes network settings. On terminal failure the summary retains a stopped final proposal. It does not operate a physical kill switch. Raw source files from both original captures were preserved.

This first capture can use the currently installed historical model camera image; no reflash is required merely to try it. The phone-position stream need not be running for this isolated follower check. Keep iPhone USB tethering available for internet while laptop Wi-Fi is connected to the deck's existing AP. Do not run a second AI Deck TCP client or cfclient.

Keep laptop Wi-Fi power saving off after connecting to the deck AP. If it has been restored, disable it from a user terminal:

```bash
sudo iw dev wlp0s20f3 set power_save off
iw dev wlp0s20f3 get power_save
```

Check for `Power save: off` after reconnecting and before typing `ready`. Leave propulsion disabled. Set the camera up in daylight or a well-lit room, with light on the front of the person and a full-body view near the center. Leave the view empty for about five seconds, hold still in the center for about ten seconds, then take a small step toward or away from the camera, hold again, and leave the frame at the end. These holds make the visible and empty periods easier to identify in the saved frames.

From the repository's `aideck-person-following/` directory:

```bash
/usr/bin/python3 -B tools/monitor_aideck_follow.py \
  --receive-only --motor-safety mixed-two-two \
  --seconds 30 --save-images \
  --output "data/model-runtime-$(date +%Y%m%d-%H%M%S)"
```

`mixed-two-two` means two motors electrically disconnected and the **other two** propellers removed. Every motor retaining a propeller must be disconnected. If all four props are removed, use `--motor-safety props-removed` instead. The script requires `disabled` with power off, then tells the operator to power the stationary drone, connect laptop Wi-Fi to `WiFi streaming example` and type `ready`. It checks/binds the direct Wi-Fi route before opening the stream. Historical interface is `wlp0s20f3`; pass `--interface` if it changed. This is user-run, with no radio or aircraft control connection.

Stand centered in the drone camera's view, pause, move slowly toward/away, briefly step out of view and return. This checks model decisions and response gaps, not flight. Q in the terminal followed by Enter is not implemented as a special command here: **Ctrl+C ends the receive-only capture and logs a stopped final proposal; it is not a drone emergency stop**. Send the output folder for offline review.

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

## Remaining route to flight

1. Review the baseline follower capture, then install/verify the continuous variant if needed for the test duration. Verify actual command semantics and delay, including target absence. Do not infer a physical improvement from reduced telemetry volume.
2. Complete the [corrected propulsion-disabled estimator bench](../aruco-positioning/docs/estimator_bench.md). The last physical attempt sent zero positions because alignment failed. The local-START fix is tested but awaits physical retest. Check scale, source delay, camera/world/body alignment and estimator response in the intended close region.
3. Implement and propulsion-disabled-test the shared live command owner, keyboard motor cut, stale model/position rejection, bounded flight region and onboard/link-loss behavior. Slow predictions must not block stabilization, keyboard input or watchdog service. Holding/zeroing intent must still use healthy localization. ArUco pose loss is not a guarantee of hover. Marker yaw/tilt/occlusion and body offset must be handled; a single upright marker may disappear during model-requested turns.
4. Conduct a separately readied low stationary hover, then a few slow model-driven forward/backward movements inside the reliable camera-visible area. Medium-range tracking remains an open deferred issue. No unrestricted following or obstacle avoidance is claimed.

Model inference has historical physical evidence. ArUco fusion, integrated command execution, integrated stops and following flight remain unvalidated. This checkpoint does not arm, take off, flash, connect to the aircraft or start either camera automatically.
