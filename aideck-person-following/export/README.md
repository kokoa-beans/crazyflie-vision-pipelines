# Quantization and release tooling

`run_plain_follow_release.py` drives calibration-set construction, export, DORY-semantic comparison, generated application validation and promotion. `archive/` contains helper scripts still used by that path plus historical investigations.

The pipeline root's `run_plain_follow.sh` is the entry point. Full regeneration needs its training/NEMO/DORY environments, external DORY, COCO and representative/hard-case images; those inputs are not bundled. Configure `--dory-root` and other local paths explicitly.

The production checkpoint and generated `application/` are packaged separately, so integrity checking and the pinned GVSOC application check do not require retraining. See the [pipeline README](../README.md).

The [August 2026 handoff manifest](../artifacts/handoff_2026_08/MANIFEST.sha256) covers the archived ONNX files, checkpoints and golden outputs. The archived HybridFollow simulator export had SHA-256 `97c5f53d663680bf67ac2987f9a3ef79f5b0d30506adc16bff2280c355f1960a`, identical to the [retained HybridFollow ONNX](../artifacts/handoff_2026_08/onnx/hybrid_follow_dory.onnx). Use that file for either archived graph reference. The active export tools still write their respective output paths.
