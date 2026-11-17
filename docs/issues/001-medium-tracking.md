# Open: medium marker coverage and motion dropouts

Status: **open, deferred during close-range first-hover integration**. Deferring this issue does not make medium-range flight supported.

GitHub tracking: [issue #1](https://github.com/kokoa-beans/crazyflie-vision-pipelines/issues/1).

Source: user-run `iphone-medium-motion-20261116-221443-631262`; numerical evidence and source hashes: [medium_motion_20261116.json](../evidence/medium_motion_20261116.json).

- Five clips completed; 90 saved original JPEG hashes/dimensions verified; receiver accounting and quality replay matched.
- Still detection 214/217, movement 140/227, tilt 197/220, return still 216/221, deliberate cover/recovery 143/229.
- All 910 raw XYZ estimates failed the unchanged 30 px marker-size screen; 204 other frames had no detection. All 1,114 controller-preview samples stayed blocked.
- Stationary marker shortest edge was about 18–19 px. Movement included a 2.73 s detection loss.
- The 6.87 s cover gap overlaps the user's roughly seven-second cover; do not call that an additional recovery delay.
- Raw stationary range spread was about 31/30 mm; possible hand motion included. The 0.215 m between-clip median difference is not a measured return error.
- JPEG receipt remained about 30 FPS; host-age rejections and receiver errors were absent. Exposure age remains unknown.

Suspect this issue if later feedback disappears near the outer working region, tracking becomes intermittent during tilt/movement, or estimates fluctuate as marker image size shrinks. It can cause loss of fresh external feedback and estimator drift; it is not evidence of an onboard control fault.

Follow-up: increase native marker pixel coverage and repeat motion/loss checks, verify timing and coordinate/scale behavior, and validate any proposed detector/screen change independently. Do not hide it by holding the last pose or declaring unscreened poses flight-ready. Current first-hover work targets a smaller close-range region and keeps this issue open.
