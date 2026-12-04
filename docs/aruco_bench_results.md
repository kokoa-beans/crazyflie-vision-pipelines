# What the ArUco bench tests showed

An upward-facing iPhone watched a square ArUco tag attached to the underside of the Crazyflie. The laptop estimated the tag’s position and sent it to the drone. The tests checked whether the drone’s position estimate followed those updates, what happened when the stop mechanisms triggered, and whether the faster detector made better use of the same camera images.

## Did the drone’s position estimate follow the camera?

**Yes, during the hand-carried sweep.** The two estimates moved together in all three directions. Out of 600 paired readings, the median absolute difference was 3.3 mm on X, 3.7 mm on Y, and 1.8 mm on Z. The drone was held by hand with propellers attached, and all recorded motor outputs were zero.

The closer the dots are to the dashed diagonal, the more closely the two estimates agree. Each dot summarizes 75 readings grouped by camera position. Absolute accuracy would require a separate physical reference. [Position measurements](validation.md#aruco-position-check--2026-12-04)

![Three plots compare camera and onboard readings on X, Y and Z. The grouped readings follow the dashed line for equal positions.](figures/aruco_position_agreement.png)

![Two equal-scale crops from the upward-facing phone show the underside tag filling more of the image at 31 cm than at 73 cm.](figures/aruco_sweep_camera_views.png)

The same tag seen from below during the sweep. The camera estimated a depth of **31 cm on the left** and **73 cm on the right**. Both crops use the same pixel scale, so you can see how much smaller the tag appears farther away. [Photo source notes](evidence/README.md#camera-photo)

## What happened when a stop was triggered?

**The drone reported zero motor output and a supervisor lock in all three runs.** The laptop observed both conditions about 95 ms after a manual stop request, 66 ms after the tracking-loss cutoff request, and 1.05 s after watchdog keepalives stopped.

The 66 ms starts at the cutoff request. The last usable camera position came about 510 ms before that request, shown by the dashed orange segment. The times include the delay in sampling and receiving telemetry. Camera photos were too far apart to show the cutoff itself. [Cutoff measurements](validation.md#aruco-cutoff-checks--2026-12-04)

![Three timelines show when the laptop observed zero motor output and a supervisor lock. The tracking-loss row also shows the gap before the stop request.](figures/aruco_stop_checks.png)

Saved frames show the drone was held by hand with propellers attached during these stop runs. These observations describe the recorded firmware response. For future motor tests, disconnect the battery, remove all four propellers, and use a stable stand. [Required bench setup](../aruco-positioning/docs/estimator_bench.md#propellers-off-hover-checks)

## Did the faster detector help?

**Yes, on the saved frames we replayed.** On the motion-sweep images, median processing time dropped from 89 ms to 35 ms per image. The faster detector also produced a position that passed the geometry checks on 72 of 87 images, up from 62 of 87. The separate alignment capture showed a similar improvement.

Both modes processed the same images within each group. The comparison measures offline processing time and how often the software could produce a usable tag reading. The motion-sweep images were used during tuning. [Detector replay details](validation.md#fast-aruco-detector-replay)

![Paired bar charts show that the fast detector took less time and passed geometry checks on more images in both replay sets.](figures/aruco_detector_replay.png)

[Figure inputs and regeneration](evidence/README.md#regenerate-the-figures)
