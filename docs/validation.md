# Validation record

Each entry records what was tested on that revision. Start with the December 7 powered run for the current API 12 result.

- [Powered flight and video](#api-12-hover-and-first-ai-deck-yaw-follow--2026-12-07)
- [Simulator liftoff and cutoff logic](#bounded-aruco-liftoff)
- [ArUco position and stop benches](aruco_bench_results.md)
- [GAP8 parity and CrazySim following](#ai-deck-person-following)
- [Aggregate evidence and figure inputs](evidence/README.md)

## API 12 hover and first AI-Deck yaw follow — 2026-12-07

User-run flights at a 40 cm rise with `--thrust-base 57500 --xy-kp 1.3 --loss-seconds 0.8`. [Flight demo](media/README.md) · [Runbook](follow_flight.md)

**Hover.**
- The stock high-level land cut the motors about 7–10 cm above the pad in `015642`, and the aircraft tipped. The runner now lands with a relative trajectory and stops only after confirming touchdown.
- `020212` then held 10 s and landed, with X/Y within 12 cm.
- 30 s holds that started at 3.94 and 3.92 V rested reached full throttle while sinking, then overshot the ceiling. The runner now checks the resting voltage before takeoff.

**Follow, log mode.**
- `023857`: the drone climbed past the 50 cm ceiling. With the deck streaming, flight voltage averaged 3.17 V, against 3.38 V without it, and the motors saturated.
- `033305`: deck results stopped 0.2 s after takeoff, with laptop Wi-Fi power saving still on.
- `034026`, with power saving off: the deck streamed throughout. It detected the person in 4 of 8 hold results, and the proposed turn signs matched the person's image side.

**Follow, yaw mode.**
- Failures: `035726` and `043513` lost the tag during takeoff after the aircraft slid sideways and yaw-drifted at near-full throttle. `044528` left the 20 cm envelope after uncommanded yaw swings of ±18°. `052927` never settled and overshot the ceiling during landing. The first attempt, `035726`, ended in a motor cut and drop. The later logs do not establish why the aircraft yawed or drifted. The runner recorded zero turn commands across all four attempts.
- **Completed, `054036-421308`** (4.14 V at rest): the deck sent 22 results with all images saved and none dropped. During the hold, 9 results coincided with a current position. Four 10° right turns were sent as the person moved across the deck's view. After the last turn, the median onboard heading was −40.1° over 87 samples against a −40° target. The largest radius from the launch origin was 4.97 cm over the 201 onboard position samples during the hold. The drone landed normally. The motors still touched full throttle. [Aggregate flight evidence](evidence/follow_flight_20261207.json)

The ArUco suite discovered 256 tests with one environment-dependent skip in the clean checkout.

## API 11 boost-then-PID liftoff — 2026-12-07

A review of the 2026-12-06 hover attempts, including `aruco-hover-20261206-213723-158274`, found three causes. The logged collective needed to leave the pad and to hold height was in the mid-to-high 40,000s. The stock `posCtlPid.thrustBase` is 36,000, so the PID lost height after every handoff. Most attempts ended on an API 10 cutoff (frame age, tracking gap, height disagreement or the adaptive phase limit) rather than an unsafe state. Regressing camera X/Y acceleration against attitude while airborne gave the wrong sign. That points to the tag mount. The tag was rotated before the next powered runs, which recorded positive slopes on both axes.

API 11 removes the height comparison, the timed-frame packet, the adaptive collective and the 5.5 s limit. It keeps a boost of up to 500 ms at 60,000 collective, ends it on onboard-estimate clearance, rebases the takeoff trajectory and blends to the stock PID over 100 ms. The runner sets `posCtlPid.thrustBase` before flight and sends ordinary `extpos`. The desktop C checks passed with undefined-behavior sanitization. The patch applies to a clean 2026.08 checkout and builds for `cf2`. The Python suite ran 230 tests; the only 4 errors are in `test_integrated_estimator` and come from unrelated uncommitted `camera_relative` work. These initial software checks preceded the powered trials below. [Firmware and telemetry guide](../aruco-positioning/docs/estimator_bench.md#onboard-liftoff-firmware)

### API 11 powered flights and API 12 ceiling — 2026-12-07

Five user-run flights followed. Each boost cleared the pad in 308–331 ms.
- Run 1 (`posCtlPid.thrustBase` 47,000): fell back to the pad about 1 s after liftoff.
- Run 2 (thrust base 55,000): reached 15 cm, but the 0.8 s post-ascent settle limit landed it. The limit is now 2 s.
- Runs 3 and 4 (thrust base 57,500): held 15–16 cm for 5.6 and 9.6 s. Hover collective was about 57,500–58,600, roughly 88% throttle. No motor reached saturation.
- Run 4 X/Y: a sideways oscillation with a period of about 1.9 s grew from about 2 to 8 cm RMS.
- Run 5 (`--xy-kp 1.3`): the RMS fell to 0.8–2.9 cm.

Runs 3–5 ended on host tracking loss with the aircraft 11–17 cm off centre. Run 5's last frames show the tag reaching the bottom edge of the 1080-pixel image axis. Axis regression on run 1 gave X/Y slopes of +0.99/+0.87 after the tag was rotated; before, they were −0.87/−0.75.

API 12 raises the firmware takeoff ceiling to 1 m and 5 s so the camera sees a wider area. Desktop C checks passed, the patch applies to clean 2026.08, and the flashing image reports API 12. [Flights](#api-12-hover-and-first-ai-deck-yaw-follow--2026-12-07)

## API 10 ArUco delivery and fusion timing

For the API 9 attempt with a 15 cm target, 22 forwarded frames fell between the host takeoff request and the first zero collective sample. JPEG receipt to host send return took a median 28.9 ms and a 95th percentile of 38.9 ms. Pose completion to send return took a median 2.0 ms and a 95th percentile of 3.7 ms. Pairing every send with the closest onboard state telemetry within 30 ms gave a median horizontal disagreement of 22.7 mm. For the 8 cm attempt, the same window and method yielded 31 forwarded frames, 25.9 ms median and 30.6 ms 95th-percentile receipt to send return, and 7.3 mm median horizontal disagreement. These times exclude the phone's exposure and buffering and do not establish radio delivery time or absolute position accuracy. [API 9 cutoff](#api-9-motor-lock-during-sideways-drift)

API 10 combines the two uplink messages used per boost observation into one and reduces their combined payload from 27 to 23 bytes. The firmware checks observation age again at the Kalman queue and adds a frame-indexed timing value to the existing liftoff telemetry packet. The offline hover report deduplicates observed frame indexes and distinguishes host send timing from onboard fusion timing. The firmware build, desktop checks, and two archived height-comparison replays passed. Both replays still rejected an injected 13 mm disagreement. Two user-run powered attempts ended on tracking loss. This API 10 record has no props-off deadline result. [Firmware and telemetry guide](../aruco-positioning/docs/estimator_bench.md#onboard-liftoff-firmware)

### API 10 powered tracking cutoffs

Both API 10 attempts requested a 15 cm rise and logged a supervisor lock, zero motor PWM after cutoff, and no clearance confirmation. The general `tracking_lost` outcome appeared in both traces. The logs show different paths to the loss of usable positions.

| Local session suffix | Firmware acceptance to cutoff | Forwarded / observed in fusion telemetry | Median JPEG receipt to host send return |
| --- | ---: | ---: | ---: |
| `213548-334290` | 419.400 ms | 11 / 11 | 23.6 ms |
| `213723-158274` | 204.671 ms | 3 / 3 | 40.3 ms |

In `213548-334290`, the first two frames after the last accepted observation finished processing in about 24 ms each. Their best reprojection errors were 2.52 and 2.36 px, above the 2 px limit. The next two frames were marked as reacquiring. The screen left a gap in the position feed even though the laptop was processing frames on time.

In `213723-158274`, the last fused frame reached the send return after 51.5 ms. The next three frames passed the position-quality check and finished after 59.1, 61.0, and 61.8 ms from JPEG receipt. The first had less than 1 ms left before the laptop's 60 ms cutoff. The other two already exceeded it. None of the three was logged as sent. JPEGs arrived roughly every 33 ms, and the time waiting to start processing increased from near zero to 30.9 ms. The three delivered observations took at most 1 ms from onboard dispatch to fusion at the timing field's resolution. The firmware ended the boost 75.932 ms after the last usable height comparison.

The local API 9 and API 10 code both use the 60 ms freshness cutoff during launch and a 75 ms timeout after the last usable height comparison. The first six processed frames whose JPEGs arrived after the takeoff request had a median JPEG-to-pose time of 26.5 ms in the comparable API 9 attempt and 53.9 ms in the second API 10 attempt. The final preflight second had 30 processed frames in both sessions, with medians of 25.2 and 23.5 ms, respectively. These separately recorded runs identify a processing backlog around the later takeoff. A controlled A/B session is needed to attribute the slowdown to a software revision or to other load. [API 9 sideways drift](#api-9-motor-lock-during-sideways-drift)

The offline camera receiver replay fed saved position-eligible JPEGs from `213723-158274` at 30 fps, keeping video sample writes enabled. Each configuration ran twice and the comparison used the same 93 capture indexes per trial after startup. With preview snapshots enabled, two OpenCV threads gave 23.6 ms median and 29.8 ms p95 from JPEG receipt to pose ready, versus 26.5 and 40.2 ms with three threads. Four threads gave 27.1 and 34.6 ms. Three threads with preview snapshots disabled gave 26.4 and 35.8 ms. Marker detections, corners, poses and position-screening decisions matched for all compared frames. The replay excludes the live stream, radio traffic, and the preview viewer. It did not reproduce the 60 ms stall.

### API 10 camera processing timing

The ArUco hover runner uses two OpenCV threads by default. The multipart receiver passes complete JPEG reads through as the original bytes and assembles short reads as needed before the same boundary validation. The replay compared the previous three-thread configuration with both host changes using saved 1920×1080 JPEGs from the three latest API 9 and API 10 15 cm attempts. A paced multipart source fed the real receiver, grayscale decode, detector and pose pipe at 30 fps. Preview snapshot encoding and periodic original JPEG writes were enabled. The measured interval starts when the parser returns the JPEG and ends when the receiving process takes the screened pose from the pipe.

| Replay input | Samples per configuration | Previous median / p95 (ms) | Updated median / p95 (ms) |
| --- | ---: | ---: | ---: |
| Frames near takeoff | 288 | 18.90 / 24.04 | 17.64 / 19.41 |
| Takeoff and earlier preflight frames | 288 | 19.32 / 25.02 | 18.30 / 26.07 |

Each configuration consumed 96 measured frames per trial across three trials per input, excluding the first four frames. All compared frames had identical JPEG hashes, marker detections, corner coordinates, poses and screening decisions. Both input sets contained rejected frames.

To check the mixed input's higher p95, six more trials per worker count used the updated receiver on both sides. Across the 95 common frame indexes per trial, JPEG receipt to pose consumption was 19.41 ms median and 25.65 ms p95 with three workers and 18.14 ms median and 25.52 ms p95 with two. The parser's separate in-memory benchmark used one 387,926-byte JPEG. Across six alternating trials of 2,500 reads per configuration, median time per read fell from 46.0 to 11.8 μs. The replay exercises the host path with a simulated source and consumer. It leaves phone, radio, estimator and motor timing unmeasured.

### Camera latency follow-up across three workloads

The comparisons used `ffe0fb1` with two OpenCV workers as the baseline, repeated the takeoff and mixed preflight inputs above, and added the same mixed JPEG sequence with uneven arrivals. The burst input cycled receipt offsets of 0, 15, 8, −8 and −15 ms around a 30 fps grid. This alternated intervals of about 17 to 48 ms. Preview snapshot encoding and periodic JPEG writes ran in all trials. The measurement starts at complete JPEG receipt and ends when the host consumer reads the pose. The scope is offline host latency.

| Candidate | Near takeoff p95 (ms) | Mixed preflight p95 (ms) | Burst p95 (ms) |
| --- | ---: | ---: | ---: |
| Separate JPEG decode worker | 20.20 → 28.54 | 23.26 → 28.27 | 25.16 → 31.39 |
| Faster CPU cores, two workers | 22.90 → 19.19 | 24.39 → 23.13 | 24.47 → 25.44 |
| Faster CPU cores, four workers | 22.90 → 21.27 | 24.39 → 23.60 | 24.47 → 24.13 |
| Faster CPU cores and scheduler utilization hint | 23.12 → 18.77 | 23.39 → 22.20 | 23.26 → 24.27 |
| Start the full image search in parallel after a fallback | 23.14 → 24.21 | 22.19 → 28.24 | 26.59 → 32.83 |
| Encode the preview in a background worker | 26.30 → 23.71 | 22.02 → 23.41 | 25.75 → 25.98 |

Each row compares a candidate with its contemporaneous baseline. Runs alternated configuration order. The separate decoder, CPU affinity and parallel search comparisons used three trials per configuration with 288 matched frames per steady workload and configuration. Their burst trials had 288, 285 and 282 matched frames, respectively. The utilization hint and preview worker used two trials, with 192 matched frames per workload apart from 190 for the burst utilization hint. The four-worker setting slightly reduced each p95 and increased the median in all three workloads. The two-worker affinity setting increased peak burst latency from 31.56 to 44.34 ms. The parallel search delivered one fewer measured burst frame per trial and changed reacquisition decisions on shared frames. For the other candidates in the table, the inputs, marker detections, corners, poses and screening decisions matched on shared frames.

An isolated decoder comparison used 331 saved JPEGs. Direct TurboJPEG with its default settings gave the same pixels as OpenCV and saved about 0.1 ms at the median. Its faster DCT setting changed pixels in all 331 images and changed the tracked corners and pose results in 131. The position eligibility decision matched on all 331 frames at the same replay timestamps. The tracking and controller paths use the baseline configuration.

#### C++ marker detection prototype

An offline prototype moved the half-size search, native-image corner refinement and full-image fallback into a single C++ call. Both implementations used the system OpenCV 4.6 with two workers. The replay used the same multipart parser, grayscale JPEG decoding, pose solver, screening, pipe, preview and recording settings. Four trials per workload alternated configuration order.

| Replay | Shared samples per implementation | Python median / p95 (ms) | C++ prototype median / p95 (ms) |
| --- | ---: | ---: | ---: |
| Near takeoff | 384 | 16.77 / 28.01 | 16.58 / 20.59 |
| Mixed preflight | 384 | 16.51 / 27.77 | 17.15 / 28.66 |
| Burst arrivals | 380 | 16.41 / 28.88 | 17.28 / 30.86 |

The interval is JPEG receipt to consumption from the pose pipe. The prototype missed one measured frame in one burst trial. On shared frames, marker detections, corners, poses and eligibility decisions matched. Step diagnostics on the frame following the gap used a different previous observation.

A separate paired detection test alternated the implementations on 331 identical decoded images. All marker observations matched. The median paired wall-time saving was 0.074 ms. Detection p95 was 23.414 ms with the Python wrapper and 23.480 ms with the native call. This isolates the detector wrapper. USB arrival, radio behavior and live estimator timing require separate measurements. The C++ prototype was exercised only in the offline replay.

#### C++ prototype tail latency investigation

In the original mixed replay, detector p95 was 17.38 ms in Python and 17.40 ms with the C++ detector. JPEG decode p95 went from 12.67 to 14.15 ms using the same decoding code. These individual percentiles describe separate timing distributions.

The missed burst frame followed frame 66 in the third original trial. Frame 66 took 21.92 ms to reach pose completion in the Python run and 50.43 ms in the C++ run. Decode took 14.00 and 21.08 ms, respectively. Detection took 7.58 and 29.01 ms. In the C++ run the following two JPEGs arrived 26 and 44 ms after frame 66, while it was still being processed. The receiver's newest-frame slot therefore replaced frame 67 with 68. The other three C++ trials processed the same frame 66 in 17.15–21.73 ms.

The original prototype allocated output arrays on every Python call, allocated scratch storage in C++, and copied the four original corners into a heap-allocated vector. The revised prototype reuses the output arrays and buffers, uses stack storage for the original corners, and reuses OpenCV's grayscale JPEG destination. The replay also runs two copies of the identical Python baseline to quantify timing variation independently of implementation changes. Both versions of the C++ prototype are offline.

| Workload | Python A p95 (ms) | Identical Python B p95 (ms) | Original C++ p95 (ms) | Revised C++ p95 (ms) |
| --- | ---: | ---: | ---: | ---: |
| Near takeoff | 19.95 | 21.83 | 25.63 | 23.60 |
| Mixed preflight | 23.11 | 23.18 | 21.77 | 23.05 |
| Burst arrivals | 23.99 | 25.19 | 25.02 | 24.20 |

These are JPEG receipt to pose-pipe consumption percentiles, pooled across three trials per configuration with alternating order. The steady workloads had 288 matched frames per configuration. Burst had 285 matched frames because the original C++ build missed one capture index in one trial. The revised prototype delivered all 96 measured frames in every trial. Shared JPEG hashes, detections, poses and screening decisions matched. The burst maximum on matched frames went from 42.94 ms in the original C++ prototype to 30.23 ms in the revision. The two identical Python controls also differed, so the timing differences cannot all be attributed to the C++ code.

In a separate same-process test, each implementation decoded and detected the same 331 JPEGs with the order rotated through all six permutations. Decoded pixels, marker detections and corners matched exactly. Median paired wall time for decode and detection improved by 0.088 ms with the original native path and by 0.176 ms with the revision, compared with Python. This isolates the work on each image from the paced receiver, preview and pose delivery.

#### JPEG decoder and half-resolution detector experiments

FFmpeg's MJPEG decoder was tested on 331 saved JPEGs with its default and integer inverse DCT settings. In this comparison the decoded luma plane differed from OpenCV grayscale by at most one intensity level. Both FFmpeg settings changed pixel values in all 331 images, and the resulting tag corners and poses differed in 130. Target counts and position eligibility decisions matched. Decoder timings from the command-line pipe are outside the in-process measurements below.

For the existing in-process decoder, libjpeg-turbo's default SIMD selection, forced AVX2 and forced SSE2 gave identical grayscale pixels for the same JPEGs. The six alternating trials included 654 measured decodes per setting after excluding the first four images per trial. Decode p95 was 5.031 ms by default, 5.032 ms with forced AVX2 and 5.375 ms with forced SSE2.

On the same 331 frames, the half-resolution detector was first tested with different adaptive threshold window sets. The full-resolution search, corner refinement and pose screens used the existing settings. Detection times were measured after grayscale decode.

| Half-resolution search | Median / p95 detection (ms) | Frames with different target count | Frames with different pose |
| --- | ---: | ---: | ---: |
| Existing 3, 13 and 23 pixel windows | 15.40 / 21.23 | — | — |
| 13 and 23 pixel windows | 14.17 / 19.61 | 0 | 0 |
| 13 pixel window | 13.80 / 19.20 | 0 | 10 |
| ArUco3 search | 15.47 / 20.95 | 1 | 1 |

The two-window candidate also lowered receipt-to-pose-pipe p95 in all three paced replays with four alternating trials and 384 matched frames per configuration per workload. All frames were delivered. Mixed and burst each repeated one image with slightly different corners and pose across four trials. Its accepted XY estimate differed by 0.00029 mm. Position screening matched on those replays.

| Replay | Existing p95 (ms) | Two-window p95 (ms) |
| --- | ---: | ---: |
| Near takeoff | 23.37 | 19.58 |
| Mixed preflight | 23.84 | 22.49 |
| Burst arrivals | 25.89 | 24.18 |

The follow-up compared 2,020 held-out JPEGs from six separate runs. Target counts, corner coordinates, poses, geometry results and temporal position eligibility matched. Both searches passed the geometry check on 791 images. Across 708 synthetic images with single and duplicate tags, varied perspective, uneven lighting, blur, and compression, target counts and geometry acceptance matched. Both searches reported multiple target tags on 285 synthetic scenes. Four synthetic frames yielded different corners and poses and both searches rejected those poses on reprojection error. The tests show a faster search on the measured inputs. They do not establish parity for arbitrary scenes or live behavior.

#### Ground truth and reduced-resolution experiments

The onboard-liftoff camera runner uses the two-window search. It decodes full-size grayscale JPEGs, refines corners at native resolution and uses the existing full-size fallback. The other camera search modes retain their parameters.

| Paced replay using the production camera entry point | Matched frames per configuration | Previous median / p95 (ms) | Two-window median / p95 (ms) |
| --- | ---: | ---: | ---: |
| Near takeoff | 384 | 17.09 / 22.93 | 16.34 / 18.72 |
| Mixed preflight | 960 | 17.22 / 23.89 | 16.56 / 23.14 |
| Burst arrivals | 384 | 15.60 / 25.20 | 14.96 / 24.22 |

The table measures complete JPEG receipt to pose-pipe consumption. Each workload ran four trials per configuration. Mixed p95 was 23.45 to 23.68 ms in those trials and 23.95 to 22.49 ms in six additional trials per configuration. The mixed row includes both batches. Frame delivery, target counts and screening decisions matched. One repeatedly replayed image accounted for the mixed and burst corner differences and had a 0.00029 mm difference in its accepted XY estimate. The clean test suite ran 226 tests with one skip.

A synthetic renderer used the stored camera calibration to generate distorted JPEG views of a 40 mm tag at known positions. Sixteen sequences included moving single tags, empty frames and frames with two copies of the target ID. The two-window and existing searches accepted the same 62 of 248 single-tag frames and had identical median and p95 XYZ errors of 0.312 and 0.783 mm on that subset. Both rejected all 32 empty frames. Both reported a usable single pose on 40 of 72 duplicate-tag images in this harder synthetic set. That agreement establishes parity with the existing search on these images. It also exposes a limit of the current detector on this synthetic duplicate scene. It does not establish physical accuracy or flight readiness.

On 419 saved JPEGs from four sessions replayed at 30 fps timestamps, the two-window path reduced the in-process decode-and-detect p95 from 26.82 to 25.47 ms. It matched target counts and all 159 accepted frames, with identical accepted XYZ estimates. A one-window search cut the p95 to 24.57 ms and passed nine more duplicate-tag images in the separate synthetic test. Starting at quarter resolution was slower than the existing search in the 419-image prototype comparison. Periodic local search was faster than the existing search and slightly slower than two windows alone.

Direct half-size JPEG decode and detection reduced the in-process p95 to 14.46 ms. It changed eligibility on three recorded replay frames and accepted none of the 248 synthetic single-tag frames, compared with 62 for the existing search. A second prototype found the marker in the half-size JPEG and refined corners using full-resolution pixels decoded from a crop. That recovered the original synthetic acceptance and error. With a separate `djpeg` process for each crop, the p95 was 37.03 ms. Using this path only after a prior detection brought p95 to 26.87 ms. A call to the crop decoder inside the camera process was not timed. [libjpeg-turbo partial image decoding](https://github.com/libjpeg-turbo/libjpeg-turbo/blob/main/doc/libjpeg.txt)

### Offline XY prediction on recorded launches

The replay estimated XY velocity from the two latest consecutive forwarded camera poses and projected the latest pose ahead by 1/30 s. Two candidates capped the horizontal displacement at 5 mm and 10 mm. All three methods, including holding the last pose, were scored against the next forwarded camera pose. A triple was eligible when both JPEG receipt intervals were 25–45 ms and the third pose became ready after the second pose was sent. The launch window ran from the host takeoff request to the first zero collective sample after nonzero collective or the recorded stop, whichever came first.

| Recorded session suffix | Scored / forwarded | Hold last, median / p95 (mm) | 5 mm cap, median / p95 (mm) | 10 mm cap, median / p95 (mm) |
| --- | ---: | ---: | ---: | ---: |
| `202903-004767` | 63 / 65 | 1.36 / 3.03 | 0.57 / 1.48 | 0.57 / 1.48 |
| `205937-303346` | 14 / 16 | 1.35 / 4.17 | 0.35 / 2.96 | 0.35 / 2.96 |
| `210045-625799`, 8 cm target | 29 / 31 | 0.88 / 2.58 | 0.42 / 0.81 | 0.42 / 0.81 |
| `210616-178375`, 15 cm target | 20 / 22 | 3.98 / 6.59 | 0.75 / 1.70 | 0.63 / 1.26 |

In the final second before takeoff, both predictors increased the median error in all four sessions. Across the four sessions, the per-session medians ranged from 0.011 to 0.015 mm for holding the last pose and 0.020 to 0.027 mm for either predictor, with 28–29 scored frames per session. The replay measures short-horizon agreement with the same camera pipeline. Independent physical position, exposure timing, and closed-loop response still need measurement. The prediction runs in the offline reviewer.

From the repository root, replay the four local captures with this command.

```bash
/usr/bin/python3 -B aruco-positioning/tools/review_aruco_latency.py \
  --xy-prediction --hover-session \
  aruco-positioning/data/aruco-hover-20261206-202903-004767 \
  aruco-positioning/data/aruco-hover-20261206-205937-303346 \
  aruco-positioning/data/aruco-hover-20261206-210045-625799 \
  aruco-positioning/data/aruco-hover-20261206-210616-178375
```

## API 9 adaptive collective after confirmed liftoff

In the latest API 8 powered trace, collective started falling around 0.30 s after the takeoff request and went from 60,000 to 36,000 in about 110 ms. The camera estimated 2.54 cm of rise at the clearance decision and a peak rise of 7.9 cm before the descent. The run ended at the operator stop without a settled hover. It supplied no measured hover trim.

API 9 holds full collective until the two-frame clearance check and a ready altitude controller. The full-thrust launch is still subject to the 500 ms deadline and the 5 cm and 0.4 m/s guards. After handoff, a separate closed-loop phase adjusts from the applied command with a normal downward limit of 2,000 units/s and a recovery limit of 12,000 units/s. The firmware holds the command for small vertical-speed errors. The larger of screened camera height and onboard height informs braking. The predictive brake increases its reduction rate as the drone approaches the target, and the hard brake gives the PID priority. The X/Y and attitude loops keep using the ArUco-fed state.

In the desktop C fixture, the normal adjustment reached 58,500 after 750 ms of continuous reduction from 60,000. A delayed iteration still removed only two units. A simulated descent paused the reduction and then raised collective, and zero vertical error held it steady. Separate cases exercised the deadline, invalid or missing camera observations, camera-aided braking, the hard speed limit, and the landing blend. Both archived height-comparison replays still rejected an injected 13 mm disagreement. These checks exercise the command logic with specified inputs. Flight response and the hover collective remain to be measured. [Hardware check and telemetry](../aruco-positioning/docs/estimator_bench.md#onboard-liftoff-firmware)

The desktop C tests passed with undefined-behavior sanitization. The clean Python suite ran 224 tests with one skip. The patch built for `cf2` against Bitcraze 2026.08, and inspection of the flashing image verified API 9, the 500 ms readback, both adaptive slew constants, and the braking lookahead.

### API 9 props-off pass and powered motor lock

The December 6 props-off run reported `bench_passed`, `deadline_expired` at 500.172 ms, and zero motor outputs with supervisor lock. The subsequent powered attempt completed clearance at 422.042 ms after acceptance and exited full-thrust launch at 425.149 ms. The regular collective samples stayed at 60,000 through boost.

Protective braking began by the first sample after release. At 0.658 and 0.669 s after the host request, both samples reported braking mode. During that interval the applied collective fell from 39,693 to 31,917. The camera's latest position had just crossed 9 cm in launch-local coordinates, the 8 cm target plus the hard-brake margin, while the onboard estimate was climbing. The first peak was about 13.1 cm of rise in the camera estimate and 10.6 cm onboard. The drone descended before the motor stop and recorded no hover entry.

At the start of the tracking gap, camera frame 1054 finished processing about 24 ms after receipt. It detected the tag but had 2.40 px best reprojection error, above the 2 px position limit. Frames 1055 and 1057 also exceeded the pose error limit. Frame 1055 additionally took 71 ms to process. The position-quality tracker accepted frame 1060 after reacquisition, once the motors had already stopped.

The last external-position receipt tick was 46330. The last nonzero collective sample was at onboard tick 46430 and the first zero was at 46440, consistent with expiry of the 100 ms onboard freshness window during adaptive flight. The host first observed the lock at about 1.24 s after takeoff and issued the backup stop after the motor output had already reached zero. The firmware logs the motor mode and supervisor state but does not record which adaptive guard requested the stop. The evidence points to loss of fresh external position as the trigger.

### API 9 motor lock during sideways drift

A later powered attempt used a 15 cm target. Firmware confirmed clearance 420.428 ms after acceptance and left the full-thrust launch at 421.502 ms. In adaptive mode, collective declined from 59,989 to 59,718 over 140 ms of onboard sampling. Protective braking then became active. The first zero collective sample arrived about 0.728 s after the host takeoff request, while the remaining recorded climb continued toward a peak camera rise of 15.9 cm. The host reported the lock at about 0.80 s.

The onboard X estimate moved from 3.86 to 4.78 cm in the state samples bracketing the cut, crossing the adaptive controller's 4 cm per-axis position guard. The latest external-position receipt tick was 42672, five ticks before the first zero collective sample. Nearby camera frames continued to pass the pose checks, and roll and pitch samples stayed within their 10° bounds. The evidence points to the X guard. The firmware records a general motor-lock outcome and leaves the exact triggering condition unlogged.

## API 8 slower reduction after the handoff

In the API 7 powered run, the PID reduced collective from 35,945 at the first sample after release to 34,307 about 90 ms later. The onboard height estimate was still rising around the time of that low command. API 8 starts a temporary collective floor at the release command, capped at the configured hover trim. With fresh external position and sufficient headroom, it reduces the floor by up to 10 command units per 1 ms iteration during a climb and pauses the reduction during a descent. The PID can request more thrust throughout. The contribution fades as the estimated climb approaches the target and during the final 100 ms of its 500 ms post-handoff window. [API 7 run evidence](#api-7-powered-ramp-and-post-handoff-descent)

An offline replay interpolated the API 7 trace by onboard timestamp and fed its PID commands and estimated motion to the compiled C floor logic at 1 ms intervals. At the original command minimum 90 ms after the first release sample, collective was 34,307 in the API 7 trace and 35,045 with the new logic. The lowest command in the first 130 ms was 34,307 in the trace and 34,735 with the new logic. The replay holds the recorded motion and feedback commands fixed. The aircraft response and whether the change prevents the descent remain unverified.

The desktop C checks passed with undefined-behavior sanitization. The clean Python suite ran 222 tests with one skip. Both archived camera-height replays detected an injected 13 mm disagreement. A clean Bitcraze 2026.08 checkout built the patch for `cf2`. The flashing image matched the ELF flash sections and contained API 8, the 500 ms limit readback, and the compiled trim constants. [Firmware and telemetry guide](../aruco-positioning/docs/estimator_bench.md#onboard-liftoff-firmware)

### API 8 props-off pass and powered tracking cutoff

The December 6 user-run props-off bench passed. Firmware reported `deadline_expired` 500.324 ms after acceptance. The runner observed all four motor outputs at zero and a supervisor lock.

The subsequent video-recorded powered run used an 8 cm target and the default 2.5 s ascent. It ended on `tracking_lost` 169.060 ms after firmware acceptance, 75.081 ms after its last usable comparison. Every boost-active sample reported 60,000 collective. The last comparison showed less than 0.1 mm of rise on both sensors. The trace recorded no clearance, ramp, or post-handoff activity. The following telemetry showed zero motor PWM and supervisor lock.

The next two camera poses passed geometry checks but had aged 63.2 and 62.5 ms by ordinary XYZ forwarding, beyond the 60 ms timed liftoff limit. For those frames, JPEG receipt gaps were about 33 ms, decode through pose took 40.0 and 37.7 ms, and queue age at processing start reached 11.6 and 20.3 ms. The stream was still delivering frames. The trace identifies a processing backlog and leaves the contribution from video recording unmeasured.

### OpenCV thread count and direct pose delivery

Each setting processed the same 263 saved 1920×1080 JPEGs from the API 8 powered attempt twice. Every setting produced identical marker detections, corners, pose estimates, and screening decisions with the same supplied ages. On the 120 JPEGs screened for position in the original capture, three threads gave the lowest 95th-percentile JPEG-to-pose time in the offline sweep.

| OpenCV threads | Median (ms) | 95th percentile (ms) | 99th percentile (ms) |
| --- | ---: | ---: | ---: |
| 2 | 20.24 | 20.46 | 20.70 |
| 3 | 17.15 | 18.20 | 20.13 |
| 4 | 17.44 | 30.25 | 36.20 |
| 6 | 19.88 | 33.91 | 38.20 |
| 8 | 26.17 | 34.72 | 37.37 |
| 12 | 23.33 | 35.07 | 39.43 |

A separate paced replay fed archived JPEGs into the camera subprocess at 30 FPS with preview and JPEG saving active. Each configuration contributed 218 observations over two passes. With direct delivery and two threads, the 95th-percentile time from JPEG receipt to the hover process fell from 46.5 to 34.4 ms. Three threads brought it to 31.9 ms. From pose completion to the hover process, the 95th-percentile time fell from 10.6 ms with file polling to 1.0 ms with direct delivery and two threads, or 1.3 ms with three. All three configurations delivered every sampled frame in the measurement window. The replay ended at the host consumer and used archived JPEGs in place of the live USB source and radio.

That revision selected three OpenCV threads for onboard liftoff. The camera publishes the screened pose before preview and recording work. The runner wakes on pose or keyboard input and uses a 10 ms idle timeout to check safety conditions. The pipe discards older queued results on overflow. The clean Python suite ran 223 tests with one skip, including replacement of queued poses and parity between published and saved pose fields. [Runner guide](../aruco-positioning/docs/estimator_bench.md#onboard-pulse-check)

## API 7 thrust ramp

In the API 6 powered capture, the first two 10 ms samples of the late taper dropped by about 10,400 and 14,700 collective units. API 7 begins a linear reduction earlier, once the onboard estimate has risen 1 cm and is climbing with a usable, agreeing camera observation in the tracking window. It moves toward the PID's configured hover trim before the two-frame clearance decision. After clearance, it applies the same rate limit toward the live PID command and releases the override when the commands meet. The rate is capped at 240 units per millisecond, with a 240-unit maximum adjustment per motor-control iteration. The existing boost guards apply until release. An incomplete transfer ends the boost at the 500 ms deadline and latches the motor stop.

In a desktop fixture with timing representative of the API 6 run, the ramp started at 360 ms and reached the example trim of 36,000 around 460 ms. With clearance at 471 ms and a rebased PID output of 35,600 available at 480 ms, release occurred at 481 ms after a final 160-unit step. Other checks covered a stationary start, missing camera agreement, a delayed iteration, losing feedback, and hitting the deadline before commands met. The fixture fixes the observed timing and example PID command. It does not predict the drone's motion under API 7.

The patch applied and built for `cf2` on a clean Bitcraze 2026.08 checkout. Inspection of `cf2.bin` verified API 7, the 500 ms readback, the compiled guards, and the new slew rate. The desktop C checks passed with undefined-behavior sanitization, the Python suite ran 219 tests with one skip, and both archived height-comparison replays still rejected an injected 13 mm discrepancy. [Bench instructions and telemetry](../aruco-positioning/docs/estimator_bench.md#onboard-liftoff-firmware)

### API 7 bench and powered tracking results

Two December 6 props-off attempts ended on tracking loss at 379.779 and 75.874 ms. A later attempt passed with a contiguous pulse, zero on all four motor outputs, supervisor lock, and `deadline_expired` at 500.373 ms.

The subsequent powered run accepted the takeoff request and compared two camera observations. It cut on `tracking_lost` at 180.012 ms, 75.912 ms after its last comparison. The next two position-eligible poses were more than 60 ms old when the host forwarded their position data, so the timed observation path withheld them. The applied collective was 60,000 up to the cut. The run recorded neither clearance nor ramp activity.

### API 7 camera timing and start cue

The powered run logged 130 forwarded preflight poses with a median host receipt-to-forward age of 35.0 ms and a p95 of 64.4 ms. In all 129 intervals, the prior pose aged past 60 ms before the next forwarding event. The previous cue recalculated readiness at that threshold, which caused flicker while the estimator remained settled.

The onboard liftoff runner now decodes directly to grayscale and allows an explicit start request to wait up to 100 ms for a valid launch frame. The 60 ms launch age limit and firmware tracking limits still apply. A rejected frame, failed preflight, lost bench interlock, or expired wait cancels the request.

Paired replay of 132 saved 1920×1080 JPEGs from three powered runs and one props-off run showed identical marker IDs and position-geometry acceptance. Across the 114 images screened for position in their source runs, median JPEG-to-pose time fell from 27.6 to 21.4 ms with two OpenCV threads. The largest absolute camera Z difference was under 0.001 mm. This offline replay excludes receiver queue, preview, and radio timing. The host update's live effect remains to be measured. The clean Python suite ran 222 tests with one skip.

### API 7 powered ramp and post-handoff descent

The December 6 powered run confirmed clearance 440.619 ms after firmware acceptance and ended the boost at 447.616 ms. The applied collective command had already begun to fall before clearance. The 10 ms onboard samples show a reduction from 60,000 to the configured trim of 36,000 over about 100–110 ms. The largest drop between successive samples with the override active was about 2,349 command units. The adjoining samples at override release read 36,000 and 35,945.

After release, the onboard height estimate peaked at 5.24 cm about 0.61 s after the takeoff request and dropped to 2.43 cm about 0.81 s after the request. During the reversal to upward motion, the PID collective command fell from about 46,800 to 32,000 over 40 ms while the height reference remained near 5.1 cm. The ramp's rate limit had ended by then. These readings capture the motor command before mixing and the onboard height estimate. Physical thrust and contact with the stand remain unverified.

The operator pressed the terminal kill key about 1.58 s after the takeoff request. The log then showed a supervisor lock and zero on all four motor outputs. The run ended before hover entry.

## API 6 gradual thrust handoff

After the two-frame clearance check, the firmware starts a vertical reference at the measured height and speed, brakes the initial motion, and finishes at the original height target. The PID starts its vertical loops against the new reference and uses the reference velocity together with position feedback. The motor command blends from the boost collective to the live PID output. The taper window after clearance is limited by the 30 ms maximum, the 500 ms deadline, and the time to the 5 cm guard at the allowed 0.4 m/s upward speed. Without at least one 10 ms control period to start a blend with valid feedback, the firmware cuts the motors.

The desktop C checks use a fixture based on the powered API 5 handoff at 461.759 ms and verify that the reference starts at the given height and speed, decelerates, and reaches the target. With a fixed feedback command of 36,000 in the fixture, the taper starts at 60,000 and reaches 48,000 halfway through its blend before releasing to the controller. Separate cases exercise late clearance, a missed feedback update, lost feedback, the height envelope, and invalid camera observations during taper. These tests exercise the command and reference calculations. They do not model the aircraft's response to thrust.

The patch applied and built for `cf2` on a clean Bitcraze 2026.08 checkout at `54f31e243a0b`. The flashing image matched the ELF's code and contained API 6, the 500 ms readback and the compiled deadline and envelope constants. The clean positioning suite ran 219 tests with one skip. The two legacy height-comparison replays still rejected the injected 13 mm error. [Bench instructions and telemetry](../aruco-positioning/docs/estimator_bench.md#onboard-liftoff-firmware)

### API 6 propellers-off pass

The December 6 user-run bench verified the API 6 and 500 ms readbacks. Firmware reported `deadline_expired` at 500.170 ms after acceptance. The packet trace showed a contiguous pulse at 10 ms sampling resolution, followed by zero motor PWM and supervisor lock. The launch trace contained no laptop stop command.

The new 10 ms telemetry block recorded the applied collective, nominal controller thrust, target height, and target vertical speed together. All 50 pulse-active samples reported an applied collective of 60,000, and the first pulse-off sample reported zero. Firmware logged 14 matched height comparisons, with a median absolute difference of 0.22 mm. The first arrived at 61.687 ms after acceptance, 13.313 ms within the initial 75 ms tracking window. Clearance remained unconfirmed on the stand, so the taper was inactive. [Subsequent powered run](#api-6-powered-handoff-and-tracking-cut)

### API 6 powered handoff and tracking cut

The December 6 powered test used an 8 cm target and the default 2.5 s ascent. Firmware reported `clearance_confirmed` at 470.709 ms and ended the boost at 500.332 ms after acceptance. At successive 10 ms onboard log samples around the switch, the applied collective was 60,000, 49,554, 34,849, and 33,365. The final value matched the PID output. The new vertical reference was active before the first drop in collective. The target at that point was 4.0 cm and rising at 0.28 m/s.

After the blend, the PID command continued down to about 29,600. Near 0.60 s after the request, the reference was asking for 5.5 cm with almost zero vertical speed, while the onboard estimate was at 6.4 cm and still climbing at 0.24 m/s. The onboard height peaked near 7.6 cm, then fell to about 2.2 cm before rising again. The upward-facing video shows the tag receding, approaching again, and moving partly out of frame. The video cannot resolve contact with the stand.

The first rejected frame after the last accepted pose reported a large reprojection error. Subsequent images lost the tag. The host cut on `ArUco position timed out` about 1.35 s after the request, 510.1 ms after the last accepted camera payload. Four zero motor outputs and supervisor lock followed. The run exercised the gradual handoff on hardware and recorded no hover entry.

## API 5 liftoff height timing

API 5 uses a fresh camera height as its camera launch reference and matches each later camera rise to the onboard history at the conservative host-receipt time. Firmware reports the exact two heights, frame index and comparison timestamp. The 500 ms deadline, 5 cm rise guard, 0.4 m/s upward speed limit, 12 mm agreement check, tracking and pose limits, and two-frame clearance requirement still apply. Camera exposure time remains unknown. [Liftoff implementation and log fields](../aruco-positioning/docs/estimator_bench.md#onboard-liftoff-firmware)

The patch applied and built with `make cf2_defconfig` and the ARM toolchain on Bitcraze 2026.08 at `54f31e243a0b`. Inspection of the flashing image verified API 5, the 500 ms readback, the compiled deadline, and the rise, speed, tracking and agreement thresholds. Desktop C checks exercised delayed agreement, separate launch offsets, missing history, tracking loss, cutoff priority and a genuine disagreement. The clean positioning suite ran 219 tests with one skip. [API 5 propellers-off result](#api-5-propellers-off-pass)

### Replay through the compiled C comparison

The replay estimated host-side acceptance at the midpoint of request and ACK. It used the last forwarded pre-request camera height and interpolated onboard height at estimated acceptance for the two launch references. It resampled the 50 ms onboard telemetry on its host receipt clock to a 5 ms grid. The camera match used time since ACK. The replay used logged forwarding as a proxy for when the firmware could compare and excluded state telemetry received after the original cutoff. Radio timing and the exact firmware tick are unknown.

| Recording | Original cutoff | Compared before cutoff | Largest absolute difference |
| --- | --- | ---: | ---: |
| API 3 powered attempt | `flight_envelope` at 405.623 ms | 11 frames | 2.15 mm |
| API 4 powered attempt | `height_disagreement` at 355.362 ms | 9 frames | 1.91 mm |

Adding a 13 mm camera/onboard difference to the last usable comparison in each recording triggered the C check. The forwarding record for API 4 frame 852 was 3.06 ms after the estimated cutoff, although the camera payload arrived before it. Evaluating that frame at the original cutoff as a timing sensitivity check gave a 3.82 mm difference. API 3 frame 1527 also crossed the estimated cutoff and lacked enough pre-cutoff onboard telemetry to bracket its match. The recordings cannot establish which pair triggered the API 4 stop or whether API 5 would have reached clearance.

From the repository root, run the replay against a firmware checkout with the patch applied and the two local session directories.

```bash
/usr/bin/python3 -B aruco-positioning/tools/replay_liftoff_comparison.py \
  --firmware /path/to/patched-crazyflie-firmware \
  aruco-positioning/data/aruco-hover-20261206-011310-851591 \
  aruco-positioning/data/aruco-hover-20261206-012334-298348
```

## ArUco processing time during API 5 bench tests

In the last December 6 bench run before the thread change, 630 forwarded preflight poses had a median host receipt-to-forward time of 57.1 ms, with a p95 of 71.8 ms. The median components were 17.8 ms waiting for processing, 32.5 ms for JPEG decode through pose estimation, and 6.1 ms from pose completion to forwarding. Those are medians of separate stages and need not sum to the end-to-end median. The 60 ms launch-reference limit explains why READY could come and go between camera updates while the tag stayed still.

The bench produced an onboard deadline at 500.266 ms with both height operands logged, all four PWM outputs at zero and supervisor lock. A gap in sampled pulse telemetry caused the bench to report a failure. Two subsequent motor tests stopped on tracking loss at 75.367 and 75.167 ms. Their first position-eligible payloads received after acknowledgement finished processing 60.3 and 63.2 ms after acknowledgement, before host forwarding and radio delivery. These times are relative to host acknowledgement, so they cannot identify the onboard comparison tick.

On the same 60 saved 1920×1080 JPEGs screened for position during five API 5 bench sessions, two offline passes per setting measured the fast detector and pose estimator. OpenCV's color decode stayed near 13 ms median, pose estimation took about 0.22 ms, and marker detection fell from about 18.8 ms to 12.0–12.2 ms at the median.

| OpenCV threads | Median JPEG-to-pose across passes | p95 JPEG-to-pose across passes |
| --- | ---: | ---: |
| One | 32.3–32.9 ms | 33.3–39.1 ms |
| Two | 25.5–25.9 ms | 26.2–26.6 ms |

A second comparison across all 256 saved JPEGs from the five sessions produced identical marker and pose records for one and two threads. The hover runner at that revision requested two OpenCV threads and logged per-stage processing times. Replay timing excludes camera transport, receiver queue, preview and radio delivery. [Current onboard liftoff timing](#opencv-thread-count-and-direct-pose-delivery)

### API 5 propellers-off pass

The December 6 propellers-off bench with two OpenCV threads passed. It verified the 500 ms firmware limit and recorded `deadline_expired` at 500.043 ms after acceptance. The pulse was contiguous in the 10 ms samples. Fresh telemetry showed zero PWM on all four outputs and supervisor lock, and the launch trace contained no laptop stop command. Firmware reported 13 matched camera/onboard comparisons. The median absolute height difference was 1.04 mm and the maximum was 2.02 mm. Its first comparison was at 72.529 ms, 2.471 ms before the initial 75 ms tracking cutoff.

In this run, all 143 forwarded preflight poses were under 60 ms old at forwarding, compared with 399 of 630 in the preceding run. The median capture-payload receipt-to-forward time was 33.8 ms versus 57.1 ms. The median wait before camera processing was 0.08 ms versus 17.8 ms, and median JPEG-to-pose time was 26.1 ms versus 32.5 ms. The sessions were separate live runs. Even with faster forwarding, the previous pose reached 60 ms before the next update in 139 of 142 preflight intervals. This stationary bench establishes the API 5 deadline and comparison logging. [Subsequent powered handoff](#api-5-powered-clearance-and-controller-handoff)

### API 5 powered attempt

The December 6 powered attempt used an 8 cm target and logged `tracking_lost` at 431.293 ms after acceptance. The final comparison at 397.848 ms recorded a 7.15 mm camera rise and a 15.91 mm matched onboard rise. Their 8.76 mm difference was within the 12 mm agreement limit. The stop followed that comparison by 33.445 ms. In this firmware, the tracking result can come from a fresh explicitly invalid observation or a 75 ms gap since the last usable observation. That timing identifies the invalid-observation path.

Frame 1033 still showed tag ID 1 with a short edge of 210 pixels. Its square pose fit had a 2.061 px reprojection RMS against a 2.0 px threshold. It was the only position-rejected payload received after acknowledgement and before the earliest estimated cutoff. The frame took about 25 ms from payload receipt to pose completion. The receiver had no saved JPEG for frame 1033, so the source of the fit error is unresolved. The firmware logged no clearance or hover entry. The host observed supervisor lock and all four PWM values subsequently reached zero in the lift telemetry.

### API 5 powered clearance and controller handoff

The next December 6 powered attempt used the same 8 cm target and the 2.5 s ascent. The firmware reported `clearance_confirmed` at 461.759 ms after acceptance and the pulse flag switched off. Frame 827 gave a 22.08 mm camera rise and a 27.49 mm matched onboard rise. The onboard state sample immediately after the switch reported Z of 39.4 mm and upward velocity of 0.358 m/s. Mean motor PWM fell from 55,516 in the last motor sample before the switch to 32,883 in the first one after it, a 40.8% decrease. The requested Z was about 0 mm at the first sample after the switch and was still following the original takeoff trajectory.

The estimates show continued upward motion immediately after the switch and a subsequent descent. The camera reported a peak launch-local height of about 98 mm, while the highest nearby onboard Z sample was 68 mm. The upward-facing recording places the thrust handoff near video time 27.59 s and shows the tag move farther from the lens and then closer. The view cannot establish the instant of physical contact with the stand. The commanded PWM drop is consistent with the controller seeing the aircraft above its current setpoint and still rising. PWM does not measure generated thrust.

The host observed no hover entry. Later in the run, the tag moved toward the edge of the image and the position screen stopped accepting updates. The aircraft still had nonzero motor commands until the host cut on a reported onboard Z of −54.4 mm, below the −40 mm envelope, about 3.23 s after the takeoff request. Telemetry then showed supervisor lock and zero motor output. The early thrust change and the later emergency motor cut occurred at different times.

## 5 cm boost rise guard

Firmware API 4 raises the upper onboard rise guard during boost to 5 cm. The deadline remains 500 ms, and two usable ArUco observations are still required to confirm 1 cm of clearance. Desktop C checks verified that the boost can continue through 2 cm and 4.9 cm when otherwise eligible, aborts at 5 cm, and can hand off after two agreeing frames above the former guard. The ARM binary contains the 5 cm guard and the 500 ms deadline. The clean positioning suite passed 216 tests with one skip. The prior powered run below used the 2 cm guard. [Current bench instructions](../aruco-positioning/docs/estimator_bench.md#onboard-pulse-check)

### Powered API 4 height disagreement

The operator reported a props-off pass for API 4 before the powered run. The bench directory was deleted before its telemetry could be reviewed. The powered run ended with `height_disagreement` 355.362 ms after acceptance, after 353.453 ms of commanded boost. The firmware triggered its 12 mm height-agreement check and the supervisor lock was observed.

The onboard height samples bracketing the sampled boost transition were approximately 11.5 and 20.3 mm above the prelaunch estimate, with vertical speeds of 0.212 and 0.281 m/s. The last host-forwarded camera pose around cutoff was 2.48 mm above the camera reference and had spent 38.2 ms between payload receipt and forwarding. The estimates agreed closely before the boost and separated during the climb. The available timing is consistent with comparing a delayed camera pose against a newer onboard estimate. Camera exposure timing and the exact operands at the firmware decision tick were unlogged. The run recorded no confirmed clearance or hover entry.

#### Offline timestamp comparison

The offline comparison used each run's median onboard estimate during the 150 ms before the takeoff request as the onboard zero. It interpolated the 50 ms onboard samples on the host receipt clock. For camera frame 852 near the API 4 cutoff, the estimated mismatch was 13.9 mm at pose forwarding, 7.4 mm at camera-payload receipt, and 4.1 mm at receipt after also subtracting the camera's own 150 ms pre-request median. In the API 3 run, frame 1527 showed 11.6, 5.2, and 3.9 mm for those same comparisons. Both frames arrived while the estimates were rising. These are replay approximations based on host timestamps. Exposure time and the exact values used by the firmware remain unknown.

## 500 ms liftoff deadline

Firmware API 3 allows up to 500 ms from takeoff acceptance. The camera tracking, height agreement, flight-envelope, and emergency-stop checks can end the boost earlier. The 2026.08 `cf2` firmware built successfully. Desktop C tests verified a deadline abort at 500 ms, clearance handoff at 480 ms, and a tracking timeout after observations stopped during the extended window. The fake-radio checks covered observations and handoff beyond 100 ms, an onboard stop without a host stop, and rejection of an overlong pulse.

The vertical model confirmed clearance at 460 ms with an assumed 380 ms delay before upward motion. It stopped at 500 ms with no motion by the deadline and at 80 ms with missing frames. A 30 ms modeled frame delay triggered the flight-envelope cutoff at 100 ms. These times describe the synthetic model. The previous hardware results below used the 100 ms revision. [Propellers-off cutoff check](../aruco-positioning/docs/estimator_bench.md#onboard-pulse-check)

The first hardware retry with the 500 ms runner reported `tracking_lost` at 75.136 ms. The next reported `deadline_expired` at 100.099 ms. The latter exposed a build mismatch. The flashing image contained the older 100 ms cutoff because the compiler found a sibling checkout's header before the local one. Both firmware consumers now include the header relative to their source files. The runner checks the read-only firmware limit before preflight, even when the firmware API version matches. Inspection of the rebuilt ELF and the corresponding bytes in `cf2.bin` verified the 500,000 µs cutoff and the reported 500 ms limit. The clean positioning suite passed 216 tests with one skip. The corrected binary subsequently produced the hardware cutoff recorded below.

### 500 ms hardware cutoff observation

The operator confirmed the December 6 props-off bench pass. The run reported a verified 500 ms firmware limit. The boost started 7.366 ms after acceptance and ended at 500.018 ms with `deadline_expired`, for 492.652 ms of commanded boost. The 10 ms telemetry samples showed one contiguous pulse, followed by all four PWM outputs at zero and a supervisor lock. The launch trace contained no laptop stop command.

A saved frame received 504 ms before the request shows the drone being held with propellers visible. Frames received 529 ms and 1.562 s after the request show the drone still being held with no blades visible. These stills bracket the pulse and lack exposure timestamps. Powered liftoff remains unverified.

### Powered attempt with the 500 ms firmware

The December 6 powered run ended with `flight_envelope` 405.623 ms after firmware acceptance, after 396.935 ms of commanded boost. Onboard height samples immediately before and after the recorded override transition were approximately 19.3 and 29.4 mm above the estimate at launch. The nearby vertical speed samples were 0.278 and 0.285 m/s. The 20 mm rise guard most likely triggered the abort. The firmware reports the group of guards, so the exact triggering check was unlogged.

The first screened camera payload above the 10 mm clearance criterion estimated 13.9 mm and reached the laptop 412.2 ms after the host request. The laptop forwarded that pose at 441.8 ms, after onboard cutoff. The ArUco and onboard estimates both recorded upward movement, and the session ended with no confirmed clearance or hover entry. These measurements use the upward-facing camera and onboard estimate. There was no independent side-view measurement of separation from the support.

## Bounded ArUco liftoff

The revised firmware built for the `cf2` target from the 2026.08 checkout at `54f31e243a0b`. Desktop C checks covered two consecutive clearance frames, duplicate and delayed observations, the deadline taking priority over a frame arriving at the cutoff, disagreement, and the onboard envelope. The fake-radio bench verified zero output and a supervisor lock without a host stop in its deadline case. The clean positioning suite passed 215 tests with one skip.

| Vertical simulation with an 8 cm target | Boost end | Handoff to hover |
| --- | --- | --- |
| No added delay | Clearance confirmed at 80 ms | 2.67 s |
| 10 ms added delay | Clearance confirmed at 90 ms | 2.66 s |
| 20 ms added delay | Deadline abort at 100 ms | — |
| 70 ms added delay or missing frames | Tracking abort at 80 ms | — |

These timings use synthetic camera observations and 10 ms model steps. The cutoff logic also ran in desktop C with microsecond timestamps. [Model and bench instructions](../aruco-positioning/docs/estimator_bench.md#simulate-direct-thrust-at-liftoff)

### Hardware deadline observation

A user-run session on December 6 reported `bench_passed`. The firmware started the boost 9.620 ms after acceptance and ended it at the onboard deadline 100.338 ms after acceptance. The pulse lasted 90.718 ms by firmware timestamps and 90 ms in the contiguous 10 ms radio samples. The radio trace showed nonzero motor commands during boost, then zero commands and a supervisor lock before any laptop stop command.

The operator reported a props-off pass. The original image received by the laptop 842 ms before the request shows propellers attached, and the next saved image, received 158 ms after the request, shows no visible blades. Both images show the drone being held. Camera exposure timestamps are unavailable, so the images leave the propeller state during the pulse unresolved. That run left physical clearance and controller handoff unverified.

### First powered attempt with clearance-gated firmware

A separate December 6 run used an 8 cm target and returned `deadline_expired`. The firmware started the boost 9.776 ms after acceptance and stopped it at 100.487 ms, for a 90.711 ms commanded boost. Three usable camera payloads reached the laptop between the request and the earliest possible cutoff. Their tag-height estimates ranged from −3.05 to −2.89 mm relative to the launch reference, below the 10 mm clearance threshold. These timestamps describe payload receipt. The run saved no detailed onboard height or motor PWM trace. The supervisor lock was observed, and the runner recorded no confirmed clearance or hover entry.

### Longer-boost sensitivity

Four earlier height-controlled runs saved ten radio samples each during the first 0.5 seconds after the host takeoff request. The onboard estimates varied by at most 1.8 mm within a run. Across those windows, the nominal controller output was 35,512–36,389 command units. The data cover reported commands and estimated height.

In the vertical simulation, a 50 ms delay before motion produced clearance at 130 ms with a 150 ms deadline. A 120 ms delay produced clearance at 200 ms with a 220 ms deadline. Both scenarios expired at 100 ms with the shorter deadline. With 30 ms of modeled camera delivery delay and immediate motion, the existing flight envelope stopped boost at 100 ms under both longer deadlines. These are synthetic sensitivity checks with 10 ms steps and assumed acceleration. They leave the aircraft's effective boost duration undetermined.

## ArUco height confirmation before hover

Offline tests exercised steady height confirmation, recovery after a rejected frame, tracking loss, and landing when the camera height fluctuates or the onboard estimate still shows vertical movement. Both 8 cm and 25 cm runs completed in the vertical-only model. The clean positioning suite passed 211 tests with one skip. The height thresholds and dwell time have only been exercised in software. [Hover runner guide](../aruco-positioning/docs/estimator_bench.md#short-aruco-assisted-hover-demo)

## Onboard liftoff firmware

Desktop C assertions passed for the 100 ms request deadline, the rise and speed cutoffs, non-finite estimates, and cancellation when eligibility or controller readiness is lost. The CrazySim fork's `cf2` target compiled and linked with the changed commander, localization, and stabilizer code. The compatibility build adapted the motor guard and include context to that fork. GitHub DNS resolution and the unavailable ARM toolchain blocked a local build against the official 2026.08 checkout during implementation. [Firmware notes and patch](../aruco-positioning/docs/estimator_bench.md#onboard-liftoff-firmware)

The clean positioning suite passed 203 tests with one skip. The new tests covered the firmware version gate, hardware-mode flag, one-shot request, and mismatched or rejected replies. The installed cflib also encoded the request and handled a matching reply using a fake transport.

### Onboard liftoff hardware observations

In two user-run sessions on December 5, 2026, the aircraft logged one `0 → 1 → 0` pulse before the operator pressed the terminal stop key. Preflight photos show propellers attached in both sessions. The pulse measurements use onboard timestamps from 10 ms samples. Pulse length is the interval from the first active sample to the first subsequent inactive sample. Both edges fall between adjacent samples.

| Local session start | Active pulse samples | First active to first inactive | Host time from request to operator stop | First all-zero PWM sample after stop request |
| --- | ---: | ---: | ---: | ---: |
| 23:40:38 | 9 | 90 ms | 3.91 s | 63 ms |
| 23:42:35 | 10 | 100 ms | 1.23 s | 31 ms |

Motor PWM fell after the pulse and remained nonzero until the operator stop. The supervisor lock was observed in both sessions. The first session's ArUco trace recorded 7.47 cm of displacement on the launch-frame X axis before the stop. The onboard height estimate stayed below 1 cm throughout both attempts. Neither completed the hold. These observations establish the onboard override timing with the link active. Flight stability, pad-sliding prevention, and cutoff during link loss remain unverified.

The dedicated propellers-off pulse check is software-verified with fake telemetry. It confirmed automatic stop on a complete pulse, fallback stop when a pulse is missing, and failure when the sampled pulse exceeds the tested duration. Replaying the two saved aircraft traces through the same measurement returned 90 and 100 ms. The clean positioning suite passed 207 tests with one skip. A user-run result for the new bench mode is pending. [Pulse check instructions](../aruco-positioning/docs/estimator_bench.md#onboard-pulse-check)

## Simulated direct-thrust liftoff

In the synthetic 8 cm hover run, the full-thrust phase lasted 70 ms and handed off at 2.24 cm. The runner completed the hover and landing checks. The stalled-lift test stopped after 100 ms without a handoff. The clean positioning suite passed 200 tests with one skip. The model uses ideal vertical motion and exercises the runner with in-process telemetry. Pad sliding, actual thrust, and radio handoff behavior remain unmeasured. [Simulation command and model assumptions](../aruco-positioning/docs/estimator_bench.md#simulate-direct-thrust-at-liftoff)

With an assumed 120 ms pad delay, the same model stopped at the default 100 ms cutoff. A 220 ms simulated cutoff allowed a handoff at 190 ms and 2.24 cm, followed by the 8 cm hover and landing. The command-line tests verified that the timing options require simulation. The clean positioning suite passed 213 tests with one skip. These times come from the assumed delay and modeled acceleration. [Delayed liftoff example](../aruco-positioning/docs/estimator_bench.md#simulate-direct-thrust-at-liftoff)

## Faster ArUco takeoff profile

The opt-in profile requests the same rise in 2.0 s instead of 2.5 s. For an ideal 8 cm trajectory from rest, the firmware planner's height reference at 0.5 s is 5.64 mm with the faster profile and 2.67 mm with the default. These are computed targets. Offline fake-radio tests checked the takeoff duration, entry into hold when the height check passes, and fallback to landing when it fails. The clean positioning suite passed 197 tests with one skip. Physical rise, overshoot, and sliding have not been measured with the faster profile. [Hover runner guide](../aruco-positioning/docs/estimator_bench.md#short-aruco-assisted-hover-demo) · [Firmware planner](https://github.com/bitcraze/crazyflie-firmware/blob/master/src/modules/src/planner.c#L40-L52)

## ArUco hover dashboard — 2026-12-05

The launch trace adds the onboard position estimate, controller targets, attitude, inertial readings, power, and ArUco packets sent by the laptop. All selected diagnostic fields were found in the 567-entry firmware inventory from the latest launch. The six added blocks fit within 16–24 bytes of telemetry data per packet. Offline tests covered timestamp alignment, missing fields, and logging errors. The clean positioning suite passed 195 tests with one skip. This entry predates the live telemetry results in the [API 10 record](#api-10-aruco-delivery-and-fusion-timing). [Launch telemetry instructions](../aruco-positioning/docs/estimator_bench.md#short-aruco-assisted-hover-demo)

The later 8 cm takeoff attempt moved into landing without completing the hold. From the takeoff command through the stop, the camera produced 131 usable positions across 138 processed frames and estimated a maximum rise of 3.8 cm. The stop came 0.509 s after the last usable position. This run did not save thrust or PWM, so it cannot establish how much motor output was applied. The optional lift logger now captures the height target, estimated height, thrust and four PWM channels in each 50 ms telemetry sample. The clean offline suite passed 194 tests with one skip. Live diagnostic logging remains unverified. [Recording instructions](../aruco-positioning/docs/estimator_bench.md#short-aruco-assisted-hover-demo)

The hover runner displays the existing camera and orientation preview alongside preflight status, flight phase and launch-relative rise. Offline tests exercised the phase cues and confirmed that a dashboard stop request takes priority over a terminal takeoff request. A saved JPEG and its logged pose rendered at 800×600 and 1280×800. The clean positioning suite passed 190 tests with one skip. Live window interaction and powered hover were not tested. [Dashboard instructions](../aruco-positioning/docs/estimator_bench.md#short-aruco-assisted-hover-demo)

The next user-run setup reached the 15-second start limit after detecting the tag in 18 of 178 processed frames. No frames qualified for the steady start in that window. The hover runner now waits without a preflight deadline. Offline tests exercised valid frames arriving after the old start limit, flight preflight continuing after the old 30-second limit, and a camera session continuing past its former 900-second limit. The clean positioning suite passed 191 tests with one skip. [Preflight instructions](../aruco-positioning/docs/estimator_bench.md#short-aruco-assisted-hover-demo)

After the next takeoff request, the runner stopped when an onboard estimate crossed a limit. The session recorded the supervisor lock but lacked the triggering onboard values. The runner now captures those values and can export a phone video after shutdown. Offline tests verified that MP4 frame timestamps matched irregular source timestamps, and that a simulated heading violation reported the reading and phase. The clean positioning suite passed 193 tests with one skip. Live video recording and its timing impact remain unmeasured. [Recording instructions](../aruco-positioning/docs/estimator_bench.md#short-aruco-assisted-hover-demo)

## Fast ArUco detector replay

Compared the same saved 1920×1080 JPEGs with the legacy detector and the opt-in `fast` mode. The new mode finds well-resolved markers at half resolution and refines their corners in the original image. It falls back to a full-resolution search when needed. The position geometry checks and calibration were held constant.

| Saved dataset | Mode | Detected | Passed position geometry | Median / p95 JPEG decode and pose |
| --- | --- | ---: | ---: | ---: |
| Three 40 mm motion sweeps | Legacy | 63/87 | 62/87 | 89 / 116 ms |
| Three 40 mm motion sweeps | Fast | 73/87 | 72/87 | 35 / 108 ms |
| Later 40 mm alignment capture | Legacy | 29/34 | 28/34 | 62 / 78 ms |
| Later 40 mm alignment capture | Fast | 34/34 | 33/34 | 27 / 30 ms |

![Paired bar charts compare ArUco replay processing time and frame acceptance on the same JPEGs](figures/aruco_detector_replay.png)

Fast reduced median decode and pose time from 89 to 35 ms on the motion sweeps and from 62 to 27 ms on the alignment capture. [Figure data](evidence/aruco_detector_replay.json)

The sweep images were used during tuning. All source JPEG hashes matched the capture logs. OpenCV used one thread, with detector order alternated by image. Fast gained 11 sweep geometry passes and lost one. Among 61 sweep images that passed both modes, the 95th-percentile absolute difference in estimated camera Z was 0.76 cm. The independent physical position is unknown. Sparse JPEG replay measures local processing and single-frame geometry. Live timing and temporal eligibility require a user-run capture. [Continuous detector sweep](../aruco-positioning/docs/camera_benches.md#compare-detector-modes-during-a-sweep)

The clean positioning suite passed 159 tests with one sandbox skip.

## Fast ArUco live sweep — 2026-12-03

A user-run, camera-only sweep with a 40 mm underside tag completed with 1,187 detections and 1,136 screened positions over 1,212 processed frames. Screened camera Z ranged from 26.4 to 116.8 cm. Both streams received JPEGs at about 30 fps.

| Metric after the first 2 seconds | Earlier legacy sweep | Fast sweep |
| --- | ---: | ---: |
| Detections / processed frames | 329/510 | 1,140/1,165 |
| Screened XYZ / processed frames | 223/510 | 1,091/1,165 |
| Screened XYZ per second | 4.0 | 19.3 |
| JPEG receipt to pose processing, p95 | 147 ms | 106 ms |
| Longest interval between screened XYZ updates | 7.23 s | 1.43 s |

The physical sweeps followed different motions. On a paired offline replay of the fast sweep's 29 saved JPEGs, all JPEG hashes matched, and the fast detector found 29 tags against 26 for legacy. The fast mode recovered three detections and retained all detections from the legacy replay. Median JPEG decode and pose time was 32 ms with fast and 98 ms with legacy on this replay.

The lowest local screening pass rate was 83.8% near 44.5 cm of raw estimated depth, using an 80-sample window. Frames with no detection have unknown depth. The test measures tracking availability and host processing time. Absolute height accuracy, exposure delay, radio delivery and estimator response remain unmeasured in this run.

## ArUco close-up replay — 2026-12-05

The latest camera-only sweep had a 48.56 s gap between usable positions, from 2.71 to 51.27 s into the stream. Of the 668 processed frames inside the gap, 508 had no detection, 158 failed the corner fit, and two were reacquiring. Several saved frames showed the complete tag, filling about 680 pixels across. On the same saved images, widening the search windows recovered ten detections that `fast` missed. All ten still failed the position fit. In one close-up, the observed corners missed the flat-square fit by 3.16 pixels. Perfect synthetic corners projected with the same estimated pose and calibration fit within 0.001 pixels. This confirms that the pose solver can handle that synthetic setup. The footage does not isolate paper shape, close-focus optics, or calibration error as the cause of the remaining mismatch. [Replay inputs and results](evidence/aruco_close_replay_20261205.json)

The opt-in `fast-close` mode adds a quarter-resolution search with wider thresholding windows after `fast` misses the target. It requires a large, unique tag and uses the existing full-resolution corner refinement and position checks. In the paired replay, it retained every position that passed geometry with `fast`.

| Saved frames | Tag detections, `fast` → `fast-close` | Position geometry passes, `fast` → `fast-close` |
| --- | ---: | ---: |
| Latest sweep, 29 JPEGs | 15 → 24 | 5 → 5 |
| Four Dec. 3 sweeps, 116 JPEGs | 102 → 104 | 101 → 101 |
| All 11 sweeps, 286 JPEGs | 176 → 214 | 142 → 148 |

The additional pass added roughly 6–10 ms on prior misses across the per-capture medians. The same saved images were used to tune the fallback. This offline replay measures individual frames. Tracking continuity and accuracy on the new mode still need a camera-only measurement. The clean ArUco test suite had 184 passes and one skip. [Camera-only comparison](../aruco-positioning/docs/camera_benches.md#compare-detector-modes-during-a-sweep)

## Bent-tag position preview — 2026-12-05

Four sampled images early in the latest long gap show no complete tag in view. When the tag returned, the quarter-resolution detector could recover it in many close-ups, but the corners still failed the flat-square fit. The experimental preview fits the edges of the printed pattern as well as the outer border. It allows bounded out-of-plane curvature and checks image samples left out of the fit. The result estimates the tag center and stays separate from the standard position screen.

On the same 286 saved JPEGs, 148 still passed the original geometry screen in `fast-close` mode. Of 55 large-tag fit failures eligible for the preview, 40 yielded a separate position estimate. In the latest sweep, all 17 saved images from 14.31 through 49.14 s yielded a preview estimate, with estimated depth from 7.89 to 8.09 cm. The ordinary square fit accepted zero of those 17. The new fit took a median of 26 ms on frames where it was attempted. Synthetic images with known bends in opposite directions also recovered the tag center within 0.25 mm in the rendered geometry.

The images are sparse and were used during development. The estimated depths lack a measured physical reference. Continuity through a live sweep, absolute depth, and use for control remain unverified. [Numerical evidence](evidence/aruco_flex_preview_20261205.json) · [Camera-only preview](../aruco-positioning/docs/camera_benches.md#compare-the-bent-tag-position-estimate)

<a id="propellers-off-aruco-position-check--2026-12-04"></a>

## ArUco position check — 2026-12-04

The user-run `axes` bench found a steady start and submitted 884 ArUco positions. The Crazyflie’s receipt timestamp advanced, while all 729 onboard position samples were exactly zero on all three axes. The motor-output samples were all zero. The check ended during the UP step, when the camera still tracked the tag but estimated a rise outside the 18 cm reporting limit for this run. The log establishes radio receipt. The reason the onboard position stayed at zero remains unknown. The bench now records the startup test, stabilization-loop rate, and Kalman-filter readings where the firmware reports them. [Bench instructions](../aruco-positioning/docs/estimator_bench.md#propellers-off-hover-checks)

A subsequent user-run continuous sweep passed with 600 paired height samples. The central 90% spanned 56.65 cm in the camera trace and 56.55 cm in the onboard trace, with a median absolute paired difference of 0.18 cm and correlation of 0.9998. All 603 motor-output samples were zero. The live run used the position-only START check. Replaying the saved camera trace offline also found a five-second window that passed the restored orientation check before the first onboard log. The height figures measure agreement between the two readings on a shared host timeline. Absolute accuracy and exposure-to-estimator latency remain unmeasured.

The follow-up hand-carried sweep recorded 600 matched camera and onboard samples. Transforming the logged tag positions into the START frame, median absolute differences were 3.3 mm in X, 3.7 mm in Y, and 1.8 mm in Z. The middle 90% of camera samples spanned 13.2 cm in X and 11.8 cm in Y. The longest gap was 69 ms between screened camera positions and 101 ms between observed changes to the onboard receipt timestamp within the sweep. All 603 motor-output samples were zero. Saved frames show propellers attached during this hand-carried sweep. The logs show agreement and continuity in this setup during hand movement. A powered hover and absolute position accuracy remain unmeasured.

![Camera versus onboard position for X, Y, and Z, with eight grouped medians close to the equal-reading line in each panel](figures/aruco_position_agreement.png)

Each dot shows the camera and onboard medians for 75 pairs grouped by camera position. The reported differences use all 600 individual pairs. The stream frames show the underside tag from the phone's perspective and are stored locally. [Figure data](evidence/aruco_bench_20261204.json)

<a id="propellers-off-aruco-cutoff-checks--2026-12-04"></a>

## ArUco cutoff checks — 2026-12-04

Saved phone frames show the Crazyflie was hand-held with propellers attached in all three cutoff sessions. These sessions recorded the firmware stop response. For future motor tests, disconnect power, remove all four propellers, and use a stable stand.

The user-run manual check recorded positive motor output on all four channels, then zero on all four and a supervisor lock about 95 ms after the host requested a stop. In the tracking-loss check, the last usable position was about 0.51 s old at the cutoff request. The host observed zero motor output and a lock about 66 ms later. The tag was seen again while the lock and zero output persisted. These times are measured on the laptop and include telemetry sampling and return delay. The two runs retained eight original stream JPEGs each at a five-second interval. [Bench instructions](../aruco-positioning/docs/estimator_bench.md#propellers-off-hover-checks)

The watchdog check recorded positive PWM on all four channels before the host withheld keepalives. Zero PWM and the supervisor lock were observed 1.05 s later, with no explicit host stop request recorded in the run. The camera retained 88 original JPEGs at about one per second. The radio remained connected for telemetry readback.

![Three stop-test timelines show zero motor output and supervisor lock observed after 95 ms for manual stop, 66 ms for tracking loss, and 1,049 ms for the onboard watchdog](figures/aruco_stop_checks.png)

Each elapsed time starts at the trigger named on that row. The tracking-loss row also shows the 510 ms between the last usable position and the cutoff request. The photo sampling interval was longer than the interruption, so the timeline uses the telemetry. [Figure data](evidence/aruco_bench_20261204.json)

In the orientation-checked vertical sweep, four intervals between screened camera positions exceeded the hover runner's 0.5 s cutoff. The longest interval was 0.97 s. All four were bracketed by estimated camera depths of 25–31 cm near the bottom of that sweep. The camera continued processing frames through these gaps, with tag misses, fit rejections, and reacquisition. This locates the gaps in that recorded path. Tracking continuity at the planned hover setup still needs a check.

## Camera-to-estimator latency bench

Plan-only verified a continuous vertical sweep with the 40 mm marker option. A mocked feed verified timing stamps for delivered external positions and their absence on rejected frames. Synthetic logs verified matching camera frame IDs to send calls, reference crossings at different measured heights, and unavailable telemetry results. Physical reference timing, Crazyradio and EKF response are pending. [Latency procedure](../aruco-positioning/docs/estimator_bench.md#measure-camera-to-estimator-latency)

## Repository cleanup — 2026-12-04

The clean-copy checks passed 182 ArUco tests and 47 AI-Deck tests. One AI-Deck release test was skipped because ONNX Runtime was unavailable. Packaged application integrity and all 13 C/Pillow preprocessing fixtures passed. Eight model configurations retained the same checkpoint keys, intermediate tensors, outputs, and traced graphs. Synthetic fixtures covered the shared annotations, integer files, output directory handling, and GVSOC log readers.

Local Markdown links, shell examples, and changed Python syntax passed static checks. The tracked tree had no byte-identical files. Full ONNX/DORY regeneration remains unverified for this cleanup.

## Repository cleanup — 2026-12-03

In a clean checkout, the ArUco suite passed 150 tests with one skip and the AI-Deck suite passed 47 with one skip. The archived handoff checksums, packaged application integrity, and all 13 C/Pillow preprocessing fixtures passed. Repository-relative documentation links and Bash examples passed static checks. The tracked tree had no byte-identical files after removing the redundant archived HybridFollow ONNX file.

## Upward-facing ArUco height test

The bench records one continuous pose sweep across a user-selected range. Plan-only generated one capture without opening the camera. A synthetic rotation verified combined yaw, pitch and roll about the starting pose. A mocked stream verified that the live overlay and the row linked to a saved JPEG carried the same angle estimate. Capture tests covered missing values in the CSV and preserving a partial sweep after an early preview stop. [Bench procedure](../aruco-positioning/docs/camera_benches.md#upward-facing-aruco-height-test)

## Markerless iPhone pose bench

The offline phone bench reconstructs a square motor-hub layout from four hand-labeled image points using the existing provisional intrinsics. It reports unusable images, ambiguous solutions, XYZ, and rotation relative to the first usable pose. Synthetic projections recovered all eight yaw steps with negligible numerical residual. A synthetic saved-JPEG session exercised the JSON output, missing-feature accounting, and stationary summary with mocked user input. All 148 existing positioning tests passed in a clean source copy with the bench changes. The working tree's pre-existing camera-relative alignment edits caused four integration-test errors in the local copy. No real phone capture or interactive labeling session was exercised. [Bench procedure](../aruco-positioning/docs/camera_benches.md#markerless-iphone-pose-bench)


## Onboard yaw intent bench

The yaw diagnostic and regular PFV1 camera image compiled with the pinned GAP8 SDK and existing `plain_follow` weights. The diagnostic ELF includes the `PF_YAW` STM32-console report. The regular camera ELF retains the Wi-Fi stream entry point. A native C test matched the Python yaw policy for 20 synthetic tensors, covering all nine horizontal bins, both visibility states, ties and negative visibility. A separate parser test covered valid and inconsistent reports. On a clean copy, 47 of 48 host tests passed and the optional ONNX Runtime test skipped. Physical flashing and console capture remain pending. [Build and software evidence](evidence/onboard_yaw_bench_20261202.json).

## Stationary height bench

The guided revision combines a 60-second static hold and two 20-second comparison holds. Mock telemetry exercised both automatic countdowns and manual preparation pauses. It verified the drift and return measurements, optional reference handling, and cleanup without motor commands.

The guided physical run collected 1,751 samples, including 1,000 in the hold windows. In the 60-second LOW window, the onboard height estimate changed by −0.9 cm between the first and last 10-second medians. It still varied by 38.6 cm from minimum to maximum, and its 5th to 95th percentile span was 20.9 cm. The RETURN median was 13.1 cm above the LOW median, compared with a 1.45 m offset in the earlier run. The true rise between the supports remains unknown. These readings show low net drift during this hold and appreciable short-term variation with propulsion off. [Guided run evidence](evidence/hover_height_guided_20261202.json).

The read-only radio bench records the onboard height estimate and barometer on two level supports and back at the starting support. An offline mocked run verified the three sampling windows, reported rise and return offset, and that the logging path issues no commander or supervisor calls.

The physical run collected 390 samples, including 241 during the three holds. The estimate and barometer rose by about 2.13 m and 2.12 m between hold medians. The actual support gap is unknown, so rise accuracy could not be evaluated. The operator confirmed the drone returned to its original spot. At that spot, the estimate was 1.45 m above its starting hold median and the barometer was 1.43 m above its own starting median. The estimate's peak-to-peak spread within each hold was 0.25–0.37 m. This run shows poor height repeatability with propulsion off. The bench now accepts an unknown reference and records no rise error in that case. [Aggregate review](evidence/hover_height_20261202.json).

## Laptop yaw-assist rehearsal

The manual-only keyboard bench bypasses the model stream and retains the zero-thrust radio path. An offline check verified that pilot yaw passes through, assist keys have no effect, and Enter latches the cut before another command.

The optional propeller-free motor check sends neutral steering and bounded thrust for a short Space pulse. Offline checks exercised the thrust cap, release and expiry, the emergency latch, and rejection of assisted firmware modes. Motor response remains to be observed on the hardware.

The offline tests verify that a fresh turn changes only yaw, manual yaw overrides it, and expiry restores the pilot's input. The bench forces zero thrust, and Enter cuts before the next command. A headless pygame event reached the same cut path. Radio reception, supervisor lock readback and flight still need user-run verification. [Yaw bench procedure](model_driven_mvp.md#yaw-only-pilot-assist-bench).

The first user-run bench opened the radio and reported an unlocked supervisor, then hit the old startup check that also rejected the armed state. The bench now accepts an idle auto-armed controller, records supervisor flags before and after the run, and gives cflib a writable cache inside the session folder. The startup regression is verified with mocked supervisor states. [Bitcraze arming behavior](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/supervisor/arming/).

The retry logged 749 zero-thrust setpoints over 24.84 seconds. The supervisor reported unlocked at startup and locked after Enter. The loop received 21 distinct AI Deck results, including three current results while Space was held. Every prediction reported target absent. The 22 nonzero yaw ticks came from manual input. The run verifies the radio lock and live inference receipt. [Aggregate replay evidence](evidence/yaw_bench_20261201.json).

The next run recorded 37 model results and 1,355 zero-thrust setpoints over 44.97 seconds. Thirteen distinct model results supplied yaw on 134 ticks, all at −10°/s. Each was an unexpired turn with Space held and zero manual yaw. Timer shutdown locked the supervisor. The operator was unsure about the framing, and no images were recorded. The optional `--save-inputs` flag now saves the model's grayscale input by frame ID for the next check. Actual body rotation and flight remain untested. [Live yaw evidence](evidence/yaw_model_bench_20261201.json).

The framing run logged 1,353 zero-thrust ticks and matched all of them on replay. Five distinct predictions supplied −10°/s on 52 ticks and three supplied +10°/s on 31 ticks. There was a saved model input for each of the 39 results in the command log. The example left and right views at frames 25 and 39 produced opposite yaw signs. The model reported a person on 15 of the 39 results. The timer locked the supervisor at shutdown. Physical rotation and flight have yet to be tested. [Framing run evidence](evidence/yaw_both_directions_20261201.json).

The keyboard-only practice mode uses the bench key mapping and yaw mixer with simplified dynamics and a fake transport. It lets the operator practice altitude changes, momentum correction, landing and yaw override without a radio connection. Its simulated thrust and motion do not establish safe settings or readiness for real flight. The CLI prevents combining practice with radio mode.

## Combined model and ArUco bench preparation — 2026-12-01

The optional `--with-follower` bench runs the model stream and estimator feed together after alignment. The model lease and position bridge retain their existing host-age limits. A mocked combined phase verified that camera rejection, camera silence and model expiry each suppress logged motion. A synthetic PFV1 packet passed through the live reader code with a fake socket, then through the proposal and position gates. Plan-only mode opened no hardware. The ArUco suite ran 148 tests with one existing sandbox skip. The follower suite ran 39 tests with one optional export test skipped. This December 1 entry covers the diagnostic bench. The [December 7 flight](#api-12-hover-and-first-ai-deck-yaw-follow--2026-12-07) used the integrated hover runner. [Combined bench procedure](model_driven_mvp.md#combined-follower-and-aruco-bench).

## Follower visibility follow-up — 2026-12-01

The second 30 s retry with power saving off delivered 23 consecutive predictions at 0.79 Hz. The maximum result gap was 1.81 s across 22 intervals. The model output 12 target-absent results, six turns, three back-away proposals and two distance holds. Between frames 15 and 16 the centered person moved closer, the size bucket changed from 2 to 3, and the policy changed from hold to back away. The person was visible in several farther inputs marked absent. No approach or empty-scene interval was observed. The floating-point checkpoint marked 11 of the same 23 inputs visible and agreed on 21 visibility decisions. All 24 image pairs, 71 record checksums and 595 logged proposal rows were verified offline. [Aggregate evidence](evidence/model_runtime_visibility_20261201.json).

## Follower streaming retry and visibility review — 2026-12-01

With Wi-Fi power saving recorded off at startup, the user received 24 complete predictions in 30 seconds. The median result interval was 1.23 s and the maximum was 1.25 s across 23 intervals. All 24 raw/input pairs, 72 record checksums and 595 replayed proposal rows matched. The deployed model produced 22 target-absent results and two turn proposals. The floating-point checkpoint marked four of the same 24 staged inputs visible. Both versions missed the person in several full-body views in the dim, backlit sequence. The next capture compares recognition under brighter front lighting. [Aggregate retry evidence](evidence/model_runtime_retry_20261201.json).

## Follower runtime physical review and host liveness fix — 2026-12-01

Two user-run 60 s captures received seven and two complete predictions; results stopped after 8.74 s and 2.36 s. The trailing silent intervals were 51.26 s and 57.64 s. All nine raw/input pairs matched the reference preprocessing; all 27 record FNV checks passed. Both 1,191-row proposal logs replayed exactly, with all proposals zero and all nine visibility outputs negative. This verifies logged proposal expiry and data consistency, not physical following, recognition accuracy or current flight readiness. A person is visible but partly table-obscured in the newer second frame; the older last frame mainly shows the ceiling.

The operator confirmed the newer run remained powered and connected. The old monitor incorrectly treated duration completion with any received result as `completed_pending_review`; original logs/summaries remain unchanged and the separate review marks sustained streaming failed. Host Wi-Fi power saving was found ON afterward, not measured during capture. An attempted temporary change was denied by administrator permissions; noninteractive sudo required a password, so the setting remains unchanged. It is a possible contributor, not a root-cause conclusion.

The monitor now fails on five seconds of no model progress, logs partial byte/packet/record state, reports whole-run cadence and reads host power-save state before TCP connection. Three regression tests cover startup silence, one-result-then-silence and partial next-image stalls, using fake sockets only. Weights, decoder, proposal TTL, generated firmware and ArUco screening are unchanged. [Numerical review and source hashes](evidence/model_runtime_stalls_20261201.json).

## Model-driven MVP preparation — 2026-12-01

The user reactivated the onboard follower: GAP8 `plain_follow` supplies following intent; ArUco supplies only drone position. No person marker is required. Continuous/sampled camera firmware is compiled locally but not flashed. The new receive-only monitor is plan-only by default and has no aircraft/radio interface. Its pure model proposal lease expires on host receipt age, not exposure age, and never marks output control-eligible.

Seventeen new offline tests passed, including native-compiled camera loop limits (default 120 vs continuous beyond 120), action decoding/caps, silent/fragmented CPX expiry, duplicate/restarted IDs, sampled preprocessing checks, sample preservation on restart and no-I/O default. The full host suite ran 36 tests, 35 passed and the optional ONNX Runtime-dependent test skipped. The unchanged ArUco suite ran 147 tests, 146 passed and one existing sandbox socket-shutdown test skipped. The portable preprocessing check passed all 13 fixtures; the checkpoint integrity check passed. The pinned board SDK build succeeded; golden GVSOC reproduced the reference input hash and all 14 outputs exactly. [Aggregate evidence](evidence/model_runtime_20261201.json) records hashes and limits. No physical operation or new flight result is implied.

## First-hover integration preparation — 2026-11-17

Medium reliability is logged as [GitHub issue #1](https://github.com/kokoa-beans/crazyflie-vision-pipelines/issues/1) and deferred, without changing the data or quality screen. First-hover integration targets a small close-range region.

The external-position adapter and opt-in estimator bench are implemented. Nine offline/mocked tests cover rigid coordinate transforms, stale/rejected/duplicate/gapped/bounded samples, line framing/coalescing, props-off guards and the mocked radio path. The radio-path test checks external-position delivery, no parameter writes and no arming or commander calls. No real radio/camera/aircraft operation was run. The ArUco suite discovered 115 tests: 114 passed and one existing sandbox socket-shutdown case skipped. The later countdown change passed the nine targeted bench tests.

The supplied alignment template is deliberately unconfirmed and cannot enable radio use. Camera/world alignment, actual mounted tracking, marker-to-body transform, latency and integrated flight stop/watchdogs remain physically unvalidated. See [bench setup and boundaries](../aruco-positioning/docs/estimator_bench.md).

## AI-Deck person following

The source project records exact nine-layer and final 14-value GVSOC parity for the shipped `plain_follow` application. `application/validation/manifest.json` pins the checkpoint, selected generated files, golden output and SDK image digest.

Later hardware diagnostics matched the golden input/output on three cold boots, and two additional staged inputs matched simulator results. The separate physical camera path captured frames, verified preprocessing and logged follow proposals. One 25-frame retry reported about 613 ms instrumented inference and 0.81 results/s. These are historical project results; the publication pass does not repeat Docker, hardware or flight tests.

![Fixed-input GAP8 cold-boot inference and stationary-camera timing](figures/aideck_measurements.png)

The left panel covers one fixed-input inference per cold boot. The right covers stage means from the 25-frame stationary-camera retry. Stage timings and host cadence have different scopes. [Numerical inputs](evidence/aideck_validation.json)

The optional CrazySim bridge is present as source, but depends on a separately modified simulator checkout. Its incoming-target test recorded reversal in simulation after a paused-sensor-cadence change. Forward and backward following were tested in simulation. The December 7 powered demonstration used heading-only following.

## ArUco positioning

The fixed-camera stationary comparison used unknown absolute ranges and operator-confirmed stationary targets. After the first 10 seconds:

| Fixed reference | Processed frames | Detected / raw XYZ | XYZ accepted |
| --- | ---: | ---: | ---: |
| Close | 198 | 198 | 198 |
| Medium | 193 | 175 | 0 |
| Far | 193 | 0 | 0 |

Medium rejections were due to the configured minimum marker edge, not complete loss of raw positions. Far had actual detection loss. All 81 original JPEG samples were hash/dimension checked locally. They are not published.

[Stationary comparison plot](figures/aruco_availability.png) · [Synthetic corner comparison plot](figures/corner_refinement.png)

On the same 17 settled medium samples, candidate corner refinement changed estimated-range standard deviation from 35.8 to 28.3 mm. The median model range also shifted substantially, so lower variation is not proof of accuracy. On synthetic 16-pixel markers, median known-corner RMS changed from 1.25 to 0.26 pixels; at 32 pixels it increased from 0.16 to 0.28 pixels. Detection counts stayed unchanged across 223 saved JPEGs. Those images remain private, and development data were reused during candidate selection.

The measured 800 mm A/B/A test is postponed. The user supplied an unmeasured five-clip medium motion/cover/recovery capture on 2026-11-16; all five clips completed. Of 1,114 processed frames, 910 had raw XYZ, all rejected as too small; 204 had no detection. Every logged-only controller sample remained blocked. Movement detection was 140/227 (61.7%), including a 2.73 s loss. All 90 saved JPEG samples, receiver accounting and quality replay were verified. Screening remains unchanged; the candidate is explicit opt-in and never control-eligible. No camera capture was launched by the agent.

![Detection and screened XYZ availability by medium-motion clip](figures/medium_motion_20261116.png)

The clip denominators include startup. The stationary tag's shortest edge was about 18–19 px, below the 30 px screen. Host JPEG receipt was about 30 fps, and processing ranged from 11.7 to 12.4 fps. Exposure age remains unknown.

The operator confirmed roughly seven seconds of marker cover, agreeing with a 6.87 s no-detection interval. Exact uncover/recovery latency is unknown. Both still clips were confirmed stationary at the designated medium area; precise marker-center/orientation replacement was not confirmed, so their 0.215 m raw median separation is not a measured return error. The next milestone remains improved medium pixel coverage and movement/loss reliability. See [aggregate results](evidence/medium_motion_20261116.json).

## Logged-only preview — 2026-11-16

The pure camera-coordinate correction preview is software-tested for origin acquisition, correction direction/vector limits, stale/rejected/gapped/backward timestamps and invalid coordinates. Eight mocked runner checks verify separate readiness/countdowns for five test types, cancellation, interruption, failure retention and selected mode. No transport or aircraft API is present in the preview module. Each new motion test type is a separate clip; inter-clip reconnections are not continuous tracking evidence.

Offline replay of the full historical close log produced 304 holds, three correction proposals and nine blocked samples; the medium log stayed blocked on all 306 samples and acquired no origin. Those logs used the original detector and include startup. This is a behavior check on existing quality decisions, not a new candidate capture or physical controller test. The original raw positions and proposals remain local; aggregate counts and source hashes are in [relative_preview.json](evidence/relative_preview.json).

## Reproducibility limits

Code, generated model artifacts and numerical calibration are included. COCO, private calibration/camera images, capture logs, local simulator modifications and recovery firmware images are excluded. [SOURCE_MANIFEST.json](../SOURCE_MANIFEST.json) records the imported paths and original hashes. [VALIDATION.json](../VALIDATION.json) preserves the early packaging and bench checks.
