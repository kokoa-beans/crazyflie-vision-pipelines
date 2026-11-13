# Quantization and release tooling

`run_plain_follow_release.py` drives calibration-set construction, export, DORY-semantic comparison, generated application validation and promotion. `archive/` contains helper scripts still used by that path plus historical investigations.

The pipeline root's `run_plain_follow.sh` is the entry point. Full regeneration needs its training/NEMO/DORY environments, external DORY, COCO and representative/hard-case images; those inputs are not bundled. Configure `--dory-root` and other local paths explicitly.

The production checkpoint and generated `application/` are packaged separately, so integrity checking and the pinned GVSOC application check do not require retraining. See the [pipeline README](../README.md).
