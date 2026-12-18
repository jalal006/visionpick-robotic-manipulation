# Working in VisionPick

Use the Linux Git checkout in Ubuntu-24.04. On this machine, enter it from PowerShell with `wsl -d Ubuntu-24.04 -u ahadd --cd /home/ahadd/visionpick_ws`. The Windows desktop folder is a review snapshot.

## Environment and build

Run the following from the checkout root in Bash. Source the environment in each terminal. The shipped Milestone 1–6 launchers use the installed Jazzy packages and run the repository's Python utilities directly. There is no package under `src/` to build. The README describes the conditional colcon workflow for a future package.

```bash
source scripts/common.sh
bash scripts/check_environment.sh
python3 -m pytest -q
```

## Simulation acceptance

In the first sourced terminal, run `bash scripts/launch_workcell.sh` to include Gazebo and RViz for the full interface audit. Wait for `SCENE_READY`. In a second sourced terminal, run:

```bash
bash scripts/check_ros_interfaces.sh
python3 scripts/verify_workcell.py
```

For server-only motion verification, launch with `gui:=false` and run only `verify_workcell.py` from the block above. The full interface script queries `/rviz2_moveit`, which the GUI launch starts. Default RViz monitors the scene. Reserve `interactive:=true` for separate manual planning.

Expect a successful negative control, three measured executions (safe A, safe B, home), and a final `PASS` with exit code zero. Keep the verifier as the sole motion client throughout this run. Stop the launcher with Ctrl+C. After a failed run, inspect its logs before resetting the scene with a fresh launch. The README also documents the Milestone 1 direct-controller, MoveIt and return-home checks.

## Project conventions

- Keep the ROS domain and Gazebo partition identical across terminals. Use one project launcher at a time and retain its ownership checks and scoped shutdown.
- Keep workcell geometry and targets in `config/workcell.json`. The launcher generates the SDF under `logs/` and the scene client reads back both Gazebo and MoveIt geometry.
- Keep raw logs under ignored `logs/`. The compact, tracked evidence lives in `docs/evidence/`. Distinguish fresh measurements from tests that read historical reports.
- Check `docs/ROADMAP.md` and the actual launch and source tree before describing a capability. This project targets simulation. Milestone 3 adds optional rendered RGB and image-space block detections. Milestone 4 adds optional landmark calibration and stamped TF2 localization for uniform planar blocks.

## Camera verification and publication

Use the camera skill and docs/MILESTONE_03_VERIFICATION.md for seeded GUI, server-only, repeat, empty and missing-stream checks. Use docs/MILESTONE_04_VERIFICATION.md for landmark calibration, fixed-seed localization and clipped/empty scenes. Keep all changes local until the owner finishes personal testing and explicitly approves a push.

## Single-block manipulation

Use a fresh `camera:=true localize:=true manipulate:=true` workcell for each trial, then run `bash scripts/run_pick_place.sh` after `SCENE_READY`. The runner subscribes the read-only observer before starting the sole motion client. Check the observer verdict and controller log together. Preserve failed attempts and stop the launcher before changing seeds. See [Milestone 5 verification](docs/MILESTONE_05_VERIFICATION.md).

## Two-color sorting

Use one fresh manipulation launch with `sort:=true` for both picks. Pass `--sort` to the jaw check and runner. Preserve the first bin occupancy, acquire green again after clearance and require the independent two-object verdict. On a held-object failure stop the launcher and reset the scene. See [Milestone 6 verification](docs/MILESTONE_06_VERIFICATION.md).
