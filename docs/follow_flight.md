# AI-Deck follow flight

The Crazyflie hovers at 40 cm on iPhone ArUco positioning while the AI Deck's person detector turns its heading toward a person. The laptop runner is the only command sender. It turns at most 10° per deck result and never translates toward the person. First completed flight: `aruco-hover-20261207-054036-421308` ([validation record](validation.md#api-12-hover-and-first-ai-deck-yaw-follow--2026-12-07)).

[Flight video and timeline](media/README.md) · [System diagram](../README.md#how-it-works)

All flights are user-run. Run every command below from `aruco-positioning/`.

## Before you start

- **Firmware:** API 12 (`data/firmware-api12/cf2.bin`, [build notes](../aruco-positioning/docs/estimator_bench.md#onboard-liftoff-firmware)).
- **Drone:** battery centred and strapped, props undamaged and fully seated, tag flat on the underside, AI Deck seated. Let the motors cool for about 10 minutes between flights.
- **Camera:** iPhone facing straight up under the pad on USB tethering, with the clear cover clean over the tag area.
- **Laptop:** connect to the deck's **WiFi streaming example** network. Keep Wi-Fi power saving off on that network permanently:

  ```bash
  nmcli connection modify "WiFi streaming example" 802-11-wireless.powersave 2
  ```

## Fly

1. Unplug USB from the drone, switch it on, and wait about 15 s for the deck's Wi-Fi.
2. Turn power saving off and confirm the route. The first command should print `Power save: off`; the second should mention `dev wlp0s20f3 src 192.168.4.2`:

   ```bash
   sudo iw dev wlp0s20f3 set power_save off && iw dev wlp0s20f3 get power_save
   ```

   ```bash
   ip route get 192.168.4.1
   ```

3. Check the battery at rest. It needs at least 4.15 V, `on battery`:

   ```bash
   python -B tools/battery_check.py
   ```

4. Stand 1–1.5 m in front of the drone's nose, well lit. Fly:

   ```bash
   python -B tools/aruco_hover_demo.py --fly --onboard-liftoff --follow yaw --thrust-base 57500 --xy-kp 1.3 --loss-seconds 0.8 --min-battery-v 4.15 --marker-mm 40 --rise-cm 40 --log-lift --record-video --hold-seconds 10
   ```

   Use `--follow log` instead to record which way it would turn without sending any turn.

5. During the hold, walk slowly to one side. The window's **AI deck camera** column shows the model's input image with the person's column shaded, its proposal, and what the runner did with it.

## Review

```bash
/usr/bin/python3 -B tools/export_deck_frames.py data/aruco-hover-YYYYMMDD-HHMMSS-NNNNNN
```

This writes annotated deck frames to `follower/deck_frames/`, a run-paced `follower/deck_review.gif`, and one printed line per result. The phone's view is `camera/hover-video.mp4`. `summary.json` holds the battery check, follow counts and outcome. `launch_telemetry.jsonl` holds the flight trace and `follow`/`follow_turn` rows. Session folders are gitignored because they show the room and people.

## Safety limits

| Limit | Value |
| --- | --- |
| Turn per deck result | yaw rate capped at 10°/s, flown for 1 s |
| Heading | commanded ±75°, host cut at ±90° |
| Result use | once, only within 0.35 s, only with a current accepted ArUco position |
| Forward/back proposals | logged, never flown |
| Position | host cut 20 cm from centre; height −4 cm to rise + 10 cm |
| Tracking loss | host cut after 0.8 s without an accepted tag |
| Deck stream | follow stops after 5 s without a result; the hover continues |
| Battery | takeoff refused below `--min-battery-v` at rest |

## Troubleshooting

| Symptom | Likely cause | Fix |
| --- | --- | --- |
| Deck results stop at takeoff | laptop Wi-Fi power saving | the `nmcli` and `iw` commands above |
| Climbs past the ceiling, or sinks at full throttle | battery sag; the deck draws extra current | start at 4.15 V or more |
| Slides sideways off the pad, or yaw wobbles by itself | shifted battery, damaged prop or worn motor | re-seat the battery, swap props, check motors |
| Never detects the person | out of the deck's view, too far or too dark | stand in front of the nose, 1–1.5 m, in good light |
| Tag lost at low height | scuffed cover or slow climb | clean the cover; check thrust as above |

## Known limits

- **Thrust margin is thin.** Hover needs about 88% throttle with the AI Deck and tag, and the motors briefly saturate even in good flights.
- **Turns are coarse.** The deck produces about 0.8 results per second, because inference takes 0.6 s, so the heading changes in 10° steps about once a second.
- **Camera coverage limits translation.** The upward phone camera sees about ±22 cm at a 40 cm rise.
