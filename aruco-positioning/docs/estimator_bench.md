# First-hover integration: external-position bench

The first flight target is a short close-range hover inside a camera-visible region. Medium reliability is an [open deferred issue](../../docs/issues/001-medium-tracking.md), not a supported flight region. No launch has been authorized or performed.

## Implemented

`webcam_bench/extpos_bridge.py` converts quality-accepted marker-center XYZ using a supplied camera/world transform, rejects stale/future/duplicate/rejected/gapped/out-of-bounds samples, and calls an injected diagnostic position sink. It never holds the last pose through rejection. All flight-eligibility flags remain false.

`tools/external_position_bench.py` defaults to offline replay. Its explicit radio mode opens one Crazyradio connection, sends diagnostic `cf.extpos.send_extpos(x,y,z)` packets and logs `stateEstimate.x/y/z`. It sends no arming, takeoff, motor, movement, firmware or parameter-write commands. It requires EKF already selected (`stabilizer.estimator=2`) and otherwise stops; it does not reset/configure the estimator.

Live mode tails only complete new lines appended after connection. Saved historical frames are never replayed to the aircraft, and every delivered frame is rechecked against the current host monotonic clock. Exposure age remains unknown.

## Before a user-run radio bench

### Current physical step: unpowered mounted-marker camera check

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

### Later powered estimator bench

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

## Still required before takeoff

- Physically check transformed movement signs and estimator response with propellers removed; inspect variance/drift against hand movement.
- Align heading/gravity and handle marker-to-body offset, including attitude dependence. This bench deliberately feeds **marker center**, not a validated drone body position.
- Characterize source delay/buffering; the 200 ms host-age limit is not full sensor freshness or a validated flight threshold.
- Integrate/test keyboard stop, tracking-loss/expiry and onboard/link-loss watchdogs through the actual flight path. The separate AI-Deck stop harness is not automatically integrated here.
- Obtain separate readiness/authorization for a bounded hover, then small translations. External position reception alone does not establish autonomous navigation.

References: [external-position API](https://www.bitcraze.io/documentation/repository/crazyflie-lib-python/master/api/cflib/crazyflie/extpos/), [coordinate frame](https://www.bitcraze.io/documentation/system/platform/cf2-coordinate-system/), [supervisor stop/watchdog API](https://www.bitcraze.io/documentation/repository/crazyflie-lib-python/master/api/cflib/crazyflie/supervisor/).
