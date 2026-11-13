# AI-Deck person-following pipeline

The deployed `plain_follow` model predicts person visibility, horizontal position and apparent size. GAP8 runs the quantized network; the laptop decodes its output into proposed follow commands. This experiment is currently deferred while external ArUco positioning is developed.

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
| `tools/gvsoc_follow_runner.py`, `tools/run_crazysim_follow.py` | Optional camera → GVSOC → Crazyflie SITL bridge |
| `tools/flight_emergency_stop.py` | Separate stop/watchdog bench harness; not integrated flight protection |

## Verified checkpoints and limits

- The shipped application historically matched all 14 golden outputs and all nine layers in GVSOC.
- Fixed-input hardware inference matched across three cold boots; two additional staged inputs also matched. These are numerical parity checks.
- Stationary live-camera captures verified preprocessing and on-chip outputs. A 25-frame physical retry logged proposals at about **0.81 results/s**. No physical follow/motor commands were sent by that logger.
- Detection robustness, multi-boot streaming reliability and physical following remain unvalidated. Simulator motion does not establish hardware flight readiness.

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
