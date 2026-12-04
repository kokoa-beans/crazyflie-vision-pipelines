# AI-Deck person-following pipeline

The `plain_follow` model predicts person visibility, horizontal position and apparent size. GAP8 runs the quantized network; the laptop decodes its output into proposed follow commands. This is now the active source of following intent for the [combined MVP](../docs/model_driven_mvp.md). External ArUco supplies drone position; it does not track the person or choose the following target.

## Data flow

```mermaid
flowchart LR
    A[Himax 324 × 244] --> B[Center crop + resize 128 × 128]
    B --> C[Quantized GAP8 network]
    C --> D[14 int32 outputs]
    D --> E[CPX / Wi-Fi]
    E --> F[Laptop proposal logger]
```

The `xbin9_size_bucket4` head contains nine horizontal-bin logits, one visibility value and four size-bucket logits. Size buckets describe apparent person size; they are not calibrated metric distances. The shared proposal policy turns, approaches, holds distance, backs away or reports target absence.

## Source map

| Path | Purpose |
| --- | --- |
| `models/`, `utils/follow_task.py`, `train.py` | Network, task contract and training |
| `nemo/`, `export/`, `dory_configs/` | Quantization, export and DORY release tooling |
| `export/artifact_io.py`, `utils/coco_export_annotations.py`, `tools/checksums.py` | Shared export files, COCO annotations and integrity checks |
| `application/` | Generated GAP8 application, weights and golden input/output |
| `hardware/plain_follow_aideck/` | Separate GAP8 diagnostic and stationary camera entry points |
| `tools/capture_aideck_follow.py` | Receive frames/tensors, verify preprocessing and log proposals; no flight API |
| `tools/follow_policy.py` | Pure output decoder and proposal policy |
| `tools/follow_runtime.py`, `tools/monitor_aideck_follow.py` | Expiring, capped GAP8 proposals; user-run receive-only bench, plan-only by default |
| `hardware/plain_follow_aideck/yaw_intent.h`, `tools/capture_aideck_console.py --mode yaw` | Onboard yaw decisions and propellers-off verification over the STM32 console |
| `tools/gvsoc_follow_runner.py`, `tools/run_crazysim_follow.py` | Optional camera → GVSOC → Crazyflie SITL bridge |
| `tools/flight_emergency_stop.py` | Shared keyboard stop and watchdog logic used by the ArUco hover runner |
| `tools/yaw_assist_bench.py` | Laptop keyboard hover practice and propeller-free AI Deck yaw and Enter-stop test |
| `tools/hover_height_bench.py` | Read-only propeller-free measurement of height estimate and barometer stability |

## Bench entry points

- [Combined diagnostics](../docs/model_driven_mvp.md#combined-follower-and-aruco-bench) for recording follow proposals alongside the ArUco estimator feed.
- [Follower stream and framing](../docs/model_driven_mvp.md#follower-only-streaming-bench) for prediction cadence, coverage and target loss.
- [Pilot yaw assist](../docs/model_driven_mvp.md#yaw-only-pilot-assist-bench) for keyboard practice and propellers-off radio checks.
- [Onboard yaw intent](../docs/model_driven_mvp.md#onboard-yaw-intent-bench) for GAP8 decisions reported through the STM32 console.
- [Onboard height estimate](../docs/model_driven_mvp.md#stationary-height-check) for stationary drift and a measured change of height.

To inspect the receive-only monitor plan from this directory:

```bash
/usr/bin/python3 -B tools/monitor_aideck_follow.py --plan-only
```

The [validation record](../docs/validation.md#ai-deck-person-following) covers GVSOC parity, physical inference and receipt cadence. Physical following remains pending.

## Check the packaged application

From this directory, with Python 3 and Pillow plus a C compiler:

```bash
/usr/bin/python3 -B tools/verify_plain_follow_handoff.py
/usr/bin/python3 -B tools/check_aideck_preprocess.py
```

The first command verifies checkpoint/application hashes and the output contract. The second compares portable C preprocessing with Pillow on 13 synthetic fixtures. Neither connects to hardware.

The host environment uses `requirements_host.txt` (cflib 0.1.34, Pillow 12.2.0). Run the host tests from this directory:

```bash
python -B -m unittest discover -s tests -q
```

The release-promotion test also requires ONNX Runtime from the export environment.

With Docker and the pinned AI-Deck SDK image available, the separate GVSOC check is:

```bash
bash run_plain_follow_app_val.sh
```

Training/export use separate environments: `requirements_trainenv.txt`, `requirements_nemoenv.txt` and `requirements_doryenv.txt` are the inherited requirements, not one combined environment. Full regeneration additionally needs COCO/calibration images, DORY and compatible SDK/toolchains; datasets are excluded. Set the release driver's `--dory-root` and related environment paths explicitly.

For the optional simulator bridge, set `CRAZYSIM_ROOT` to the external, compatible CrazySim checkout and use its Python environment. That checkout's local simulator changes and person texture are not bundled; this source snapshot does not make an upstream CrazySim clone sufficient by itself.

Physical capture/build procedures require their own hardware readiness review. Keep the generated `application/` and golden references intact; build diagnostics separately. See [validation status](../docs/validation.md).
