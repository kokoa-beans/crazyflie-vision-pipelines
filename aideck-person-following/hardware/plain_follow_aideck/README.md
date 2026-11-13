# GAP8 diagnostics and stationary camera source

These entry points reuse the generated application without modifying it:

- `main.c`, `memory.c`, `alive.c`: fixed-input inference, memory/file and heartbeat diagnostics.
- `camera.c`, `preprocess.h`, `resize_coeffs.h`: Himax capture, center crop and byte-exact uint8 preprocessing.
- `vendor/cpx/`: attributed Bitcraze GAP8-to-ESP32 transport.

`tools/build_aideck_plain_follow.py` builds temporary board/GVSOC copies. Building does not flash hardware. Powered hardware/flash tests need a separate readiness check with propellers removed.

The camera path emits PFV1 records: eight little-endian uint32 header fields (magic, frame ID, kind, payload length, FNV-1a, capture/preprocess/inference times). Kinds 1/2/3 carry 324×244 grayscale, 128×128 staged input and fourteen int32 outputs. Records sharing an ID form one inference.

`tools/capture_aideck_follow.py` receives those records, verifies hashes/preprocessing and logs proposed commands. It contains no flight API. A ReadFS startup workaround and intermittent transfer/reconnect failures remain documented limitations; cold-boot streaming reliability is unvalidated.

See the [pipeline README](../../README.md) and [validation snapshot](../../../docs/validation.md).
