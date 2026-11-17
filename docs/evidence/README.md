# Evidence behind the README figures

The plotted inputs are aggregate extracts from existing local experiment records. Raw camera images, frame logs, room trajectories and network/device metadata are excluded. `provenance.json` records the original source paths relative to the source project and their SHA-256 hashes.

| Dataset | Evidence | Limits |
| --- | --- | --- |
| [aruco_distance.json](aruco_distance.json) | Physical stationary detection and accepted-XYZ counts, after 10 seconds | All processed frames are the denominator. Reference distances are unknown; acceptance is not accuracy. |
| [corner_benchmark.json](corner_benchmark.json) | Synthetic known-corner RMS medians at eight marker sizes | Detected cases only. Development data reused; not physical XYZ validation. |
| [aideck_validation.json](aideck_validation.json) | Three fixed-input hardware cold boots and a 25-frame live-camera retry | Instrumented timing, not an accuracy score. Proposals were logged, not sent to motors. Stage means and host interval are not additive. |
| [medium_motion_20261116.json](medium_motion_20261116.json) | Five new physical candidate-v2 medium clips; full-clip detection and rejection counts | Includes startup and deliberate cover. All XYZ rejected; no metric accuracy or return-error ground truth. This file carries its own source hashes. |

From the repository root:

```bash
python3 tools/render_readme_figures.py
```

The script uses Matplotlib/NumPy and only these committed JSON files; no phone, drone or private image access is required. It regenerates the README PNGs and SVGs under `docs/figures/`. Reading the source hashes requires the original local records; rendering the figures does not.
