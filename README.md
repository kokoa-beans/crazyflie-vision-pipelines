# Crazyflie vision pipelines

Two separate experiments for a Crazyflie 2.1, organized from the existing working projects.

| Pipeline | Runs on | Current result |
| --- | --- | --- |
| [AI-Deck person following](aideck-person-following/README.md) | GAP8 inference; laptop logging and simulator control | Generated network validated in GVSOC and on GAP8. Physical camera tests logged proposed commands only. Currently deferred. |
| [ArUco positioning](aruco-positioning/README.md) | Fixed iPhone camera → USB → laptop | Camera-relative marker XYZ works at close range. Reliable operation through the fixed medium location is the current target. |

Neither pipeline has established autonomous physical flight. The ArUco pipeline has no aircraft-control interface; the AI-Deck simulator bridge sends commands to SITL, while its physical camera logger only records proposals.

## Measured progress

![ArUco detection and XYZ acceptance at three fixed stationary reference positions](docs/figures/aruco_availability.png)

These are physical stationary captures, using all processed frames after the first 10 seconds. Medium often retains raw XYZ but fails the current size screen; far loses detection. The positions have no measured metre distances, and acceptance is not accuracy. [Numerical data](docs/evidence/aruco_distance.json) · [source hashes](docs/evidence/provenance.json).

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
