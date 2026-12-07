# Crazyflie vision pipelines

This repository contains two vision pipelines for a Crazyflie 2.1.

| Pipeline | What it does | Verified so far |
| --- | --- | --- |
| [External iPhone positioning](aruco-positioning/README.md) | Tracks an ArUco tag through a fixed iPhone over USB and supplies position measurements to the Crazyflie | Powered 40 cm hovers with a 10 s hold and confirmed landing. Earlier benches covered the estimate following X, Y and Z, and all three stop triggers. |
| [AI-Deck person following](aideck-person-following/README.md) | Runs person detection on the GAP8; the laptop turns the hovering drone toward the person | One completed yaw-follow flight: four 10° turns toward the person while hovering at 40 cm. |

The recorded results cover offline checks, simulation, hardware benches and user-run flights. Following is heading-only: the drone turns but does not move toward the person. [Validation record](docs/validation.md)

## Find the right guide

- [AI-Deck follow flight](docs/follow_flight.md) is the runbook: setup, the flight command, reviewing saved deck frames, and troubleshooting.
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
