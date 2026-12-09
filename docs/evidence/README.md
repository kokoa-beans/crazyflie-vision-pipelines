# Evidence index

The files below contain aggregate results from local experiments. Raw camera images, frame logs, room trajectories and network/device metadata stay local. [Validation record](../validation.md)

## Powered flight

[December 7 API 12 heading-follow flight](follow_flight_20261207.json) records the phase timings, command count, hold-window estimates, and landing result for the [three-angle demo](../media/README.md). The accompanying [validation entry](../validation.md#api-12-hover-and-first-ai-deck-yaw-follow--2026-12-07) includes the preceding attempts.

## Figure inputs

| Dataset | Evidence | Limits |
| --- | --- | --- |
| [aruco_detector_replay.json](aruco_detector_replay.json) | Same 87 motion-sweep and 34 alignment JPEGs in each detector mode | Paired offline replay. The motion images were used during tuning. |
| [aruco_close_replay_20261205.json](aruco_close_replay_20261205.json) | Paired offline close-up detector replay and full-run dropout counts | Sparse JPEGs measure detection and single-frame geometry. They were used to tune the fallback. |
| [aruco_flex_preview_20261205.json](aruco_flex_preview_20261205.json) | Curved-tag position estimates from the same 286 JPEGs | Includes held-out edge samples within each image. The captures were used for development. Absolute accuracy and continuous tracking are unmeasured. |
| [aruco_bench_20261204.json](aruco_bench_20261204.json) | Binned camera and onboard positions from 600 matched pairs, plus three stop observations | The sweep recorded zero motor output. Photos show propellers attached in the sweep and stop sessions. Stop times include telemetry sampling and return delay. |
| [aruco_distance.json](aruco_distance.json) | Physical stationary detection and accepted-XYZ counts, after 10 seconds | All processed frames are the denominator. Reference distances are unknown; acceptance is not accuracy. |
| [corner_benchmark.json](corner_benchmark.json) | Synthetic known-corner RMS medians at eight marker sizes | Detected cases only. Development data reused; not physical XYZ validation. |
| [aideck_validation.json](aideck_validation.json) | Three fixed-input hardware cold boots and a 25-frame live-camera retry | Instrumented timing, not an accuracy score. Proposals were logged, not sent to motors. Stage means and host interval are not additive. |
| [medium_motion_20261116.json](medium_motion_20261116.json) | Five new physical candidate-v2 medium clips; full-clip detection and rejection counts | Includes startup and deliberate cover. All XYZ rejected; no metric accuracy or return-error ground truth. This file carries its own source hashes. |

## Bench results

| Bench | Aggregate results |
| --- | --- |
| External estimator alignment | [First attempt](integration_attempt_20261117.json) · [Direction fit and retry](integration_directions_20261117.json) |
| Camera-only controller replay | [Relative-position preview](relative_preview.json) |
| Follower proposal runtime | [Build and mock checks](model_runtime_20261201.json) · [Streaming stalls](model_runtime_stalls_20261201.json) · [Streaming retry](model_runtime_retry_20261201.json) · [Visibility follow-up](model_runtime_visibility_20261201.json) |
| Pilot yaw assist | [Zero-thrust radio and Enter stop](yaw_bench_20261201.json) · [Live prediction expiry](yaw_model_bench_20261201.json) · [Both yaw directions](yaw_both_directions_20261201.json) |
| Onboard yaw intent | [GAP8 build and native parity](onboard_yaw_bench_20261202.json) |
| Onboard height estimate | [Two-support bench](hover_height_20261202.json) · [Guided drift and return bench](hover_height_guided_20261202.json) |

## Camera photo

The [sweep photo](../figures/aruco_sweep_camera_views.png) uses two equal-size crops from the upward-facing iPhone stream, with no resizing. The source was the December 4 hand-carried position sweep. The left crop starts at pixel (809, 437) in frame 1406 at 69.2 s after stream start. The right starts at (875, 490) in frame 1791 at 82.5 s. Each crop is 525 × 490 pixels. Original JPEGs stay local. [Source hashes](aruco_bench_20261204.json)

## Regenerate the figures

From the repository root:

```bash
python3 tools/render_readme_figures.py
```

The script uses Matplotlib, NumPy, and the numerical inputs listed above to generate PNG and SVG charts under `docs/figures/`. [Provenance](provenance.json) records the source paths and hashes for the original aggregate inputs. The new ArUco extracts identify their sources in the JSON files. Verifying those hashes requires the original local records.
