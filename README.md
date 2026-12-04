# Crazyflie vision pipelines

This repository contains two vision pipelines for a Crazyflie 2.1.

| Pipeline | What it does | Verified so far |
| --- | --- | --- |
| [External iPhone positioning](aruco-positioning/README.md) | Tracks an ArUco tag through a fixed iPhone over USB and supplies position measurements to the Crazyflie | The onboard estimate followed X, Y and Z in a hand-carried bench run. The bench logs also recorded zero motor output and a supervisor lock for all three stop triggers. |
| [AI-Deck person following](aideck-person-following/README.md) | Runs person detection on the GAP8 and logs proposed follow commands on the laptop | Physical camera inference and props-off yaw telemetry were recorded. |

The recorded results cover offline checks, simulation and hardware benches. Powered hover and combined following flight remain unverified. [Validation record](docs/validation.md)

## Find the right guide

- [What the ArUco tests showed](docs/aruco_bench_results.md) explains the position, stop, and detector results with three charts.
- [ArUco camera setup and captures](aruco-positioning/docs/camera_benches.md) covers the USB stream, marker setup and saved-frame review.
- [ArUco estimator and propellers-off checks](aruco-positioning/docs/estimator_bench.md#propellers-off-hover-checks) covers the live position sweep and three stop checks.
- [AI-Deck build and bench guide](docs/model_driven_mvp.md) covers firmware, inference and the combined diagnostic.
- [Evidence index](docs/evidence/README.md) links to aggregate results and figure inputs. [Open tracking issue](docs/issues/001-medium-tracking.md) describes the deferred medium-range work.

## Offline checks

Run these from the repository root:

```bash
(cd aruco-positioning && /usr/bin/python3 -B -m unittest discover -s tests -q)
(cd aideck-person-following && /usr/bin/python3 -B tools/verify_plain_follow_handoff.py)
(cd aideck-person-following && /usr/bin/python3 -B tools/check_aideck_preprocess.py)
```

See each pipeline README for its Python environment. The checks use saved inputs, synthetic inputs or mocks.

## Repository contents

Private captures, datasets and recovery images stay local. Git contains the provisional, device-specific phone calibration, the packaged AI-Deck model, and aggregate evidence. [Imported file provenance](SOURCE_MANIFEST.json) · [Original validation snapshot](VALIDATION.json) · [Third-party licenses](THIRD_PARTY.md)
