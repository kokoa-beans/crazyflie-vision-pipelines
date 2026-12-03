# Crazyflie vision pipelines

Two vision pipelines for a Crazyflie 2.1. The AI-Deck model estimates person visibility and direction. A fixed iPhone estimates drone pose for external positioning. A close-range hover is the first flight milestone. The [following MVP guide](docs/model_driven_mvp.md) describes how the two pipelines would work together.

| Pipeline | Runs on | Current result |
| --- | --- | --- |
| [AI-Deck person following](aideck-person-following/README.md) | GAP8 inference and laptop monitoring | Recorded physical camera inference and propellers-off yaw-assist telemetry. Continuous camera and onboard yaw diagnostic images were built. |
| [External iPhone positioning](aruco-positioning/README.md) | DroidCam over USB and laptop pose estimation | Close-range detection has physical evidence. Estimator alignment retest, upward-facing height capture, and markerless review are pending. |

ArUco fusion and controlled flight are still pending. The last two physical estimator bench attempts ended during alignment, with zero external position packets sent. [Validation record](docs/validation.md)

## Start here

- Test a tag under the drone with the [upward-facing height bench](aruco-positioning/docs/camera_benches.md#upward-facing-aruco-height-test), or try the [markerless saved-frame bench](aruco-positioning/docs/camera_benches.md#markerless-iphone-pose-bench).
- Run the [propulsion-disabled estimator bench](aruco-positioning/docs/estimator_bench.md) for the upright-tag setup.
- Find the [AI-Deck bench commands and build procedures](docs/model_driven_mvp.md) for onboard height telemetry, yaw, and follower streaming.
- Read the [validation record](docs/validation.md), [evidence index](docs/evidence/README.md), and [deferred medium-range issue](docs/issues/001-medium-tracking.md) for results and limitations.

Run commands from the indicated pipeline directory. Each pipeline README describes its runtime and dependencies.

Private captures, room/person images, datasets, recovery images and verbose logs stay outside Git. The ArUco directory includes one numerical, **device-specific provisional calibration**, plus generated checkerboard/marker assets. The AI-Deck directory includes the small model checkpoint, generated application and validation references.

[SOURCE_MANIFEST.json](SOURCE_MANIFEST.json) records the imported files and original hashes. [VALIDATION.json](VALIDATION.json) preserves early packaging and bench checks. Third-party origins and license texts are listed in [THIRD_PARTY.md](THIRD_PARTY.md).

## Offline checks

```bash
cd aruco-positioning
/usr/bin/python3 -B -m unittest discover -s tests -q
```

```bash
cd aideck-person-following
/usr/bin/python3 -B tools/verify_plain_follow_handoff.py
/usr/bin/python3 -B tools/check_aideck_preprocess.py
```

These commands use saved/synthetic inputs and mocks; they do not start phone captures or operate a drone. See the pipeline READMEs for their different dependency environments.

Regenerate the figures from committed aggregates with `python3 tools/render_readme_figures.py` from the repo root. [Figure inputs and scope](docs/evidence/README.md#regenerate-the-figures)
