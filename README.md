# Crazyflie vision pipelines

A Crazyflie 2.1 takes off, holds its position, and turns its nose toward a person. Its AI-Deck runs the person detector onboard. A fixed iPhone looks up at an ArUco tag under the drone to supply position updates.

[![Synchronized side, underside, and onboard views of the Crazyflie turning toward a person during hover.](docs/media/three-angle-preview.gif)](docs/media/crazyflie-three-angle.mp4)

[Full three-angle flight video](docs/media/crazyflie-three-angle.mp4) · [Four-turn excerpt](docs/media/yaw-follow.mp4) · [Video and test notes](docs/media/README.md)

In the December 7, 2026 flight, the drone completed a **10-second hold at a 40 cm target height**, received **four 10° right-turn commands**, and landed normally. After the last turn, the onboard heading estimate had a median of −40.1° against a −40° target. This flight demonstrated heading-only following. [Flight validation](docs/validation.md#api-12-hover-and-first-ai-deck-yaw-follow--2026-12-07)

## How it works

```mermaid
flowchart TD
    Phone["Upward-facing iPhone · sees the drone's ArUco tag"]
    Deck["AI-Deck Himax camera and GAP8 · detect the person"]
    Pose["Laptop · estimates and screens XYZ"]
    Follow["Laptop · checks the result and chooses a yaw step"]
    Flight["Crazyflie · fuses position and stabilizes flight"]
    Phone -->|USB video| Pose
    Deck -->|Wi-Fi model output| Follow
    Pose -->|Current position gates turns| Follow
    Pose -->|Crazyradio position updates| Flight
    Follow -->|Crazyradio heading commands| Flight
```

| Explore | What you’ll find |
| --- | --- |
| [iPhone and ArUco positioning](aruco-positioning/README.md) | Camera placement, tag tracking, estimator checks, liftoff, and landing |
| [AI-Deck person detection](aideck-person-following/README.md) | What the model sees, what its 14 outputs mean, and how those outputs become heading commands |
| [Flight demo and timeline](docs/media/README.md) | The flight in two cuts and the progression from simulation to powered flight |
| [Flight runbook](docs/follow_flight.md) | Current API 12 setup, flight procedure, and saved-run review |
| [Validation record](docs/validation.md) | Powered flight, simulator, and historical firmware evidence |
| [ArUco bench results](docs/aruco_bench_results.md) | Illustrated position, stop, and detector checks |

## Offline checks

Run these from the repository root after preparing the [ArUco](aruco-positioning/README.md#environment) and [AI-Deck](aideck-person-following/README.md#check-the-packaged-application) environments:

```bash
(cd aruco-positioning && /usr/bin/python3 -B -m unittest discover -s tests -q)
(cd aideck-person-following && python -B -m unittest discover -s tests -q)
(cd aideck-person-following && python -B tools/verify_plain_follow_handoff.py)
(cd aideck-person-following && python -B tools/check_aideck_preprocess.py)
```

Git contains the packaged AI-Deck model, provisional iPhone calibration, [aggregate results](docs/evidence/README.md), and edited demos. Original captures, datasets, and recovery images stay local. [Source provenance](SOURCE_MANIFEST.json) · [Validation snapshot](VALIDATION.json) · [Third-party licenses](THIRD_PARTY.md)
