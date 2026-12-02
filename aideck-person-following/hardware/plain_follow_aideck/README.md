# GAP8 diagnostics and stationary camera source

These entry points reuse the generated application without modifying it:

- `main.c`, `memory.c`, `alive.c`: fixed-input inference, memory/file and heartbeat diagnostics.
- `camera.c`, `preprocess.h`, `resize_coeffs.h`: Himax capture, center crop and byte-exact uint8 preprocessing.
- `camera_runtime.h`: bounded/continuous board-loop and image-sampling settings; defaults preserve 120 frames with all images.
- `vendor/cpx/`: attributed Bitcraze GAP8-to-ESP32 transport.

`tools/build_aideck_plain_follow.py` builds temporary board/GVSOC copies. Building does not flash hardware. Powered hardware/flash tests need a separate readiness check with propellers removed.

The camera path emits PFV1 records: eight little-endian uint32 header fields (magic, frame ID, kind, payload length, FNV-1a, capture/preprocess/inference times). Kinds 1/2/3 carry 324×244 grayscale, 128×128 staged input and fourteen int32 outputs. Records sharing an ID form one inference.

`--mode camera --camera-max-frames 0 --camera-image-every 10` builds a continuous variant that sends raw/input at frame IDs 1,11,21,... and tensors at every inference. `--camera-image-every 0` sends tensors only, without byte-exact live preprocessing evidence. These settings affect the physical board loop; the GVSOC fixture path remains two fixed-input inferences. Frame IDs never wrap/reuse; continuous mode stops at uint32 exhaustion. PFV1 does not include exposure timestamps or a boot identifier.

`--mode camera --camera-yaw-bench --camera-max-frames 0` builds a separate board diagnostic. The same GAP8 camera and network run without a Wi-Fi client. `yaw_intent.h` chooses yaw from person visibility and the horizontal bin. Each `PF_YAW` console line reports the frame ID, bin, visibility, signed yaw intent and inference time through CPX to the STM32 console. This build sends telemetry only. See the [onboard yaw bench](../../../docs/model_driven_mvp.md#onboard-yaw-intent-bench) for the hardware procedure.

`tools/capture_aideck_follow.py` receives those records, verifies hashes/preprocessing and logs proposed commands. It contains no flight API. A ReadFS startup workaround and intermittent transfer/reconnect failures remain documented limitations; cold-boot streaming reliability is unvalidated.

The original capture tool expects all three records for every collected frame. Use `tools/monitor_aideck_follow.py` for sampled/tensors-only streams; it verifies the preprocessing of any complete image samples and labels other predictions unverified. Both tools are receive-only; use only one TCP client at a time.

See the [pipeline README](../../README.md) and [validation snapshot](../../../docs/validation.md).
