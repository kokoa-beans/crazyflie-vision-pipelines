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
| `application/` | Generated GAP8 application, weights and golden input/output |
| `hardware/plain_follow_aideck/` | Separate GAP8 diagnostic and stationary camera entry points |
| `tools/capture_aideck_follow.py` | Receive frames/tensors, verify preprocessing and log proposals; no flight API |
| `tools/follow_policy.py` | Pure output decoder and proposal policy |
| `tools/follow_runtime.py`, `tools/monitor_aideck_follow.py` | Expiring, capped GAP8 proposals; user-run receive-only bench, plan-only by default |
| `hardware/plain_follow_aideck/yaw_intent.h`, `tools/capture_aideck_console.py --mode yaw` | Onboard yaw decisions and propellers-off verification over the STM32 console |
| `tools/gvsoc_follow_runner.py`, `tools/run_crazysim_follow.py` | Optional camera → GVSOC → Crazyflie SITL bridge |
| `tools/flight_emergency_stop.py` | Separate stop/watchdog bench harness; not integrated flight protection |
| `tools/yaw_assist_bench.py` | Laptop keyboard hover practice and propeller-free AI Deck yaw and Enter-stop test |
| `tools/hover_height_bench.py` | Read-only propeller-free measurement of height estimate and barometer stability |

For the pilot-assisted MVP, start with the [yaw-only bench](../docs/model_driven_mvp.md#yaw-only-pilot-assist-bench). It uses one command path for pilot input, model yaw and Enter stop.

## Verified checkpoints and limits

- The shipped application historically matched all 14 golden outputs and all nine layers in GVSOC.
- Fixed-input hardware inference matched across three cold boots; two additional staged inputs also matched. These are numerical parity checks.
- Stationary live-camera captures verified preprocessing and on-chip outputs. A 25-frame physical retry logged proposals at about **0.81 results/s**. No physical follow/motor commands were sent by that logger.
- Detection robustness, multi-boot streaming reliability and physical following remain unvalidated. Simulator motion does not establish hardware flight readiness.
- 2026-12-01: compiled a continuous camera variant with raw/input images at IDs 1,11,21,... and tensors at every inference. Generated weights/application unchanged; golden GVSOC output still exact. New image is local and **not flashed**. Seventeen new offline tests cover actual compiled loop configuration, model-derived actions, expiry, silent/fragmented input, ID restart rejection, sample preservation and default no-I/O behavior. Receipt expiry does not establish sensor freshness.

## Current user-run checkpoint

The first two 60 s attempts on 2026-12-01 received only 7 and 2 predictions, followed by 51.3 s and 57.6 s without results. All saved preprocessing/hash checks passed; all nine outputs reported target absent. The second saved frame visibly contains a partly obscured person, so that label is not proof no person was in view. The old `completed_pending_review` statuses describe timer completion and **do not pass sustained streaming**. [Offline review](../docs/evidence/model_runtime_stalls_20261201.json). Laptop Wi-Fi power saving was found ON afterward; its state during the captures and the stall cause remain unknown. The operator confirmed the newer run stayed powered and connected throughout.

Two 30 s retries with power saving off at startup sustained streaming at 0.79–0.81 Hz. The latest run marked 11 of 23 frames visible, compared with 2 of 24 in the previous run. It showed a hold-to-back-away transition in the close region and still missed the person farther away. The next bench capture focuses on approach and target loss. [Latest review](../docs/evidence/model_runtime_visibility_20261201.json) · [Previous retry](../docs/evidence/model_runtime_retry_20261201.json).

The monitor fails on five seconds without a new result, records byte and packet progress, and reports both first-to-last cadence and whole-run result rate. The 0.35 s proposal expiry runs independently of this diagnostic timeout.

The existing installed image can first be checked with the receive-only monitor; it accepts the old full-image stream as well as the new sampled/tensors-only variants. From this directory:

```bash
/usr/bin/python3 -B tools/monitor_aideck_follow.py --plan-only
```

The [MVP guide](../docs/model_driven_mvp.md) supplies the physical command and motor-disabled setup. This monitor has no radio or flight API. The diagnostic intent expires after 0.35 seconds of host receipt age, at the next sample; it may expire between every prediction at the historical 0.81 Hz cadence. That intentional behavior is **not** a validated flight setting. Do not extend the lease to conceal slow or interrupted inference.

![Recorded GAP8 fixed-input cold-boot inference and stationary-camera timing](../docs/figures/aideck_measurements.png)

The left panel shows one fixed-input inference per cold boot with exact input/tensor checks. The right shows means from a 25-frame camera retry; its logger only proposed commands. Stage timings and host cadence have different scopes and are not additive. [Numerical data](../docs/evidence/aideck_validation.json) · [source hashes](../docs/evidence/provenance.json).

## Check the packaged application

From this directory, with Python 3 and Pillow plus a C compiler:

```bash
/usr/bin/python3 -B tools/verify_plain_follow_handoff.py
/usr/bin/python3 -B tools/check_aideck_preprocess.py
```

The first command verifies checkpoint/application hashes and the output contract. The second compares portable C preprocessing with Pillow on 13 synthetic fixtures. Neither connects to hardware.

Host logging/tests use `requirements_host.txt` (cflib 0.1.34, Pillow 12.2.0). In that environment, run `python -B -m unittest discover -s tests -q`. The release-promotion test requires the additional export environment and is explicitly skipped if ONNX Runtime is absent.

With Docker and the pinned AI-Deck SDK image available, the separate GVSOC check is:

```bash
bash run_plain_follow_app_val.sh
```

Training/export use separate environments: `requirements_trainenv.txt`, `requirements_nemoenv.txt` and `requirements_doryenv.txt` are the inherited requirements, not one combined environment. Full regeneration additionally needs COCO/calibration images, DORY and compatible SDK/toolchains; datasets are excluded. Set the release driver's `--dory-root` and related environment paths explicitly.

For the optional simulator bridge, set `CRAZYSIM_ROOT` to the external, compatible CrazySim checkout and use its Python environment. That checkout's local simulator changes and person texture are not bundled; this source snapshot does not make an upstream CrazySim clone sufficient by itself.

Physical capture/build procedures require their own hardware readiness review. Keep the generated `application/` and golden references intact; build diagnostics separately. See [validation status](../docs/validation.md).
