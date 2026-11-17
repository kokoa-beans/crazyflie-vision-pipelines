# Validation snapshot — 2026-11-13

## AI-Deck person following

The source project records exact nine-layer and final 14-value GVSOC parity for the shipped `plain_follow` application. `application/validation/manifest.json` pins the checkpoint, selected generated files, golden output and SDK image digest.

Later hardware diagnostics matched the golden input/output on three cold boots, and two additional staged inputs matched simulator results. The separate physical camera path captured frames, verified preprocessing and logged follow proposals. One 25-frame retry reported about 613 ms instrumented inference and 0.81 results/s. These are historical project results; the publication pass does not repeat Docker, hardware or flight tests.

The optional CrazySim bridge is present as source, but depends on a separately modified simulator checkout. Its incoming-target test recorded reversal in simulation after a paused-sensor-cadence change. No equivalent physical following result exists.

## ArUco positioning

The fixed-camera stationary comparison used unknown absolute ranges and operator-confirmed stationary targets. After the first 10 seconds:

| Fixed reference | Processed frames | Detected / raw XYZ | XYZ accepted |
| --- | ---: | ---: | ---: |
| Close | 198 | 198 | 198 |
| Medium | 193 | 175 | 0 |
| Far | 193 | 0 | 0 |

Medium rejections were due to the configured minimum marker edge, not complete loss of raw positions. Far had actual detection loss. All 81 original JPEG samples were hash/dimension checked locally. They are not published.

On the same 17 settled medium samples, candidate corner refinement changed estimated-range standard deviation from 35.8 to 28.3 mm. The median model range also shifted substantially, so lower variation is not proof of accuracy. On synthetic 16-pixel markers, median known-corner RMS changed from 1.25 to 0.26 pixels; at 32 pixels it increased from 0.16 to 0.28 pixels. Detection counts stayed unchanged across 223 saved JPEGs. Those images remain private, and development data were reused during candidate selection.

The measured 800 mm A/B/A test is postponed. Next is an unmeasured medium motion/cover/recovery capture plus logged-only controller preview. No new physical capture was launched by the agent. Screening remains unchanged; the candidate is explicit opt-in and never control-eligible.

## Logged-only preview — 2026-11-16

The pure camera-coordinate correction preview is software-tested for origin acquisition, correction direction/vector limits, stale/rejected/gapped/backward timestamps and invalid coordinates. Eight mocked runner checks verify separate readiness/countdowns for five test types, cancellation, interruption, failure retention and selected mode. No transport or aircraft API is present in the preview module. Each new motion test type is a separate clip; inter-clip reconnections are not continuous tracking evidence.

Offline replay of the full historical close log produced 304 holds, three correction proposals and nine blocked samples; the medium log stayed blocked on all 306 samples and acquired no origin. Those logs used the original detector and include startup. This is a behavior check on existing quality decisions, not a new candidate capture or physical controller test. The original raw positions and proposals remain local; aggregate counts and source hashes are in [relative_preview.json](evidence/relative_preview.json).

## Reproducibility limits

Code, generated model artifacts and numerical calibration are included. COCO, private calibration/camera images, capture logs, local simulator modifications and recovery firmware images are excluded. Historical measurements above are documented results, not freshly reproduced physical tests. `SOURCE_MANIFEST.json` provides the copied-source inventory; publication checks are recorded separately in `VALIDATION.json`.
