# Crazyflie vision pipelines

Two vision pipelines for a Crazyflie 2.1, organized from the existing working projects. The current MVP combines them: **the trained AI-Deck model initiates following; external ArUco supplies drone position**. The person does not need a marker. See the [MVP checkpoint and user-run commands](docs/model_driven_mvp.md).

| Pipeline | Runs on | Current result |
| --- | --- | --- |
| [AI-Deck person following](aideck-person-following/README.md) | GAP8 inference; laptop decoding/relay | Reactivated for model-driven following. Continuous camera firmware built; expiring proposal monitor software-tested. New image not flashed. |
| [ArUco positioning](aruco-positioning/README.md) | Fixed iPhone camera → USB → laptop | Close-range estimator integration is prepared. Medium reliability is logged and deferred; no physical hover yet. |

Neither pipeline has established autonomous physical flight. ArUco camera tools and replay previews send no aircraft commands; a separate bench can explicitly opt into diagnostic position feedback with propellers removed. The AI-Deck simulator bridge sends commands to SITL; its physical camera logger records proposals only.

Current priority: close-range model-driven following, with a stable hover as its prerequisite. Medium reliability is an [open deferred issue](docs/issues/001-medium-tracking.md). The [external-position estimator bench](aruco-positioning/docs/estimator_bench.md) stopped during alignment in two user-run attempts; its latest fix awaits physical retest. No external positions were sent in those attempts. The bench is not a flight controller.

## Measured progress

![ArUco detection and XYZ acceptance during the latest medium movement checks](docs/figures/medium_motion_20261116.png)

Latest physical medium checks: all five clips completed, but **0/1,114 processed frames** passed XYZ screening. Still detection was high; movement detection was 61.7%. The controller preview stayed blocked. The cover/recovery fraction includes an intentional roughly seven-second cover. These full-clip counts include startup and are not accuracy measurements. [Numerical data and source hashes](docs/evidence/medium_motion_20261116.json). Earlier stationary and synthetic comparisons remain in the pipeline README.

## Start here

Each directory is a standalone working root: `cd` into it before running its commands. Both READMEs describe the data flow, important files, checks and limitations. [Validation status](docs/validation.md) separates historical physical results from checks run on this source snapshot.

Private captures, room/person images, datasets, recovery images and verbose logs stay outside Git. The ArUco directory includes one numerical, **device-specific provisional calibration**, plus generated checkerboard/marker assets. The AI-Deck directory includes the small model checkpoint, generated application and validation references.

`SOURCE_MANIFEST.json` records source paths and original hashes. Packaging changes are listed separately; the original working projects are preserved. Third-party origins and license texts are listed in [THIRD_PARTY.md](THIRD_PARTY.md).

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

All README plots render from committed aggregate data with `python3 tools/render_readme_figures.py` (Matplotlib and NumPy). [Evidence notes](docs/evidence/README.md) explain their scope. Meaningful progress is committed and pushed to the private GitHub repository; a blocked push is reported as pending.
