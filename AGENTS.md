# Project workflow

- This private repository is the publication home for both vision pipelines. After meaningful progress, update the relevant short README and evidence/status, run appropriate checks, commit and push to the existing `origin`. Do not force-push. Verify remote `main` matches the local commit before saying a change is published.
- If network/authentication prevents a push, preserve the local commit, report it as pending, and retry on the next progress update. Do not call a local commit a GitHub update.
- Source experiments may still be developed in the original `crazyflie-room-navigation` and `pytorch_ssd` workspaces. Bring across deliberate code changes with provenance; do not blindly mirror over user changes or erase those workspaces.
- Publish aggregate numerical evidence and reproducible plot inputs. Keep private room/person images, raw frame logs, trajectories, credentials, recovery images and datasets local.
- Every graph must identify its data, denominator/window and limitations. Separate physical measurements, numerical parity, synthetic comparisons and plans. Do not infer metric accuracy or flight readiness from acceptance, low spread or low reprojection error.
- Camera captures are user-run. Do not launch streams/recordings, connect to the aircraft, flash firmware, arm or send motor/flight commands automatically.
- Keep ArUco screening and calibration changes explicit. Experimental corner refinement is opt-in; raw poses remain logged and are never automatically control-eligible.
