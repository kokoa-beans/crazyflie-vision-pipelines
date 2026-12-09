# December 7, 2026 flight demo

| Video | What to watch |
| --- | --- |
| [Takeoff, hover, heading follow, and landing](flight-overview.mp4) · 22 s | The side-camera crop shows the aircraft and pad. The upward-facing iPhone crop shows the underside tag rotating. The lower panel shows the recorded flight phase, estimated rise and heading, and turn count. |
| [Four-turn excerpt](yaw-follow.mp4) · 6.5 s | The AI-Deck panel highlights the reported horizontal column. The heading target advances in four 10° steps, and the estimated heading responds. |

![Six-second excerpt of the real flight with drone and tag crops, a diagram of the AI-Deck detection, and the turn counter.](yaw-follow-preview.gif)

Both edits come from the same user-run flight, `aruco-hover-20261207-054036-421308`. The side and underside views use synchronized crops of the drone. The AI-Deck panel visualizes saved detector outputs. The panel uses approximate capture timing and holds each result until the next one appears. The turn counter uses command timestamps, so a detector result can appear before the corresponding turn. Both edits are silent. [Flight validation and run ID](../validation.md#api-12-hover-and-first-ai-deck-yaw-follow--2026-12-07)

**What the flight showed.** The drone completed the 10-second hold at a 40 cm target height and landed normally. The deck returned 22 results over the session. Nine results coincided with fresh position during the hold. Four became right turns, and the onboard heading estimate reached −42° against a −40° target. Rise and heading in the videos are onboard estimates.

## How we tested it

| Stage | Result |
| --- | --- |
| **Model export · spring–August 2026** | GVSOC matched the generated GAP8 app's reference outputs across all nine layers on a staged image. |
| **Closed-loop simulation · October 2026** | A CrazySim camera fed the GAP8 simulator. The simulated drone reversed on a back-away command after the paused sensor cadence was corrected. |
| **Real AI-Deck · November 2026** | The physical GAP8 matched the reference tensor over three cold boots. Live-camera runs verified preprocessing and logged model outputs. |
| **Position and takeoff · December 2026** | A hand-carried sweep checked that onboard XYZ followed camera updates. A separate vertical simulator exercised liftoff, handoff, and cutoff logic. Powered tests led to the completed hover and landing. |
| **Integrated flight · December 7, 2026** | The phone supplied position, the GAP8 detected the person, and the laptop commanded heading changes during the hold. Forward and backward following were exercised in simulation. |

[Model and simulator results](../validation.md#ai-deck-person-following) · [ArUco bench figures](../aruco_bench_results.md) · [Liftoff simulation](../validation.md#simulated-direct-thrust-liftoff)
