# December 7, 2026 flight demo

| Video | What to watch |
| --- | --- |
| [Full synchronized flight](crazyflie-three-angle.mp4) · 22 s | The wide side view shows takeoff, hover, and landing. The upward-facing iPhone shows the underside tag, and the AI-Deck view shows the person and the detector overlay. Includes the original side-camera audio. |
| [Four-turn excerpt](yaw-follow.mp4) · 6.5 s | Watch the person move in the side view and the underside tag rotate. The AI-Deck overlay highlights the detected image column when the model sees the person. |

![Synchronized wide side view, upward-facing ArUco view, and AI-Deck camera with its detector overlay.](three-angle-preview.gif)

The README preview uses the four-turn excerpt. Both videos come from the same user-run flight, `aruco-hover-20261207-054036-421308`. The side and underside views were aligned using motion at takeoff and landing. The AI-Deck uses approximate capture timing and holds each annotated frame until the next one appears, about every 1.2 seconds. [Flight validation and run ID](../validation.md#api-12-hover-and-first-ai-deck-yaw-follow--2026-12-07)

**What the flight showed.** The drone completed the 10-second hold at a 40 cm target height and landed normally. The deck returned 22 results over the session. Nine results coincided with fresh position during the hold. Four became right turns. After the final turn, the median onboard heading estimate was −40.1° over 87 hold samples against a −40° target. [Aggregate flight evidence](../evidence/follow_flight_20261207.json)

## How we tested it

| Stage | Result |
| --- | --- |
| **Model export · spring–August 2026** | GVSOC matched the generated GAP8 app's reference outputs across all nine layers on a staged image. |
| **Closed-loop simulation · October 2026** | A CrazySim camera fed the GAP8 simulator. The simulated drone reversed on a back-away command after the paused sensor cadence was corrected. |
| **Real AI-Deck · November 2026** | The physical GAP8 matched the reference tensor over three cold boots. Live-camera runs verified preprocessing and logged model outputs. |
| **Position and takeoff · December 2026** | A hand-carried sweep checked that onboard XYZ followed camera updates. A separate vertical simulator exercised liftoff, handoff, and cutoff logic. Powered tests led to the completed hover and landing. |
| **Integrated flight · December 7, 2026** | The phone supplied position, the GAP8 detected the person, and the laptop commanded heading changes during the hold. Forward and backward following were exercised in simulation. |

[Model and simulator results](../validation.md#ai-deck-person-following) · [ArUco bench figures](../aruco_bench_results.md) · [Liftoff simulation](../validation.md#simulated-direct-thrust-liftoff)
