# VisionPick — Autonomous Camera-Guided Robotic Manipulation

VisionPick uses a rendered Gazebo camera to locate colored blocks on a simulated UR5e worktable. OpenCV detects each block in the image, and ROS 2 TF2 converts its center and long-axis orientation into the robot base frame at image acquisition time. In the localization-only launch the arm stays parked. The optional manipulation launch uses a camera observation to pick up one dynamic red block and place it in a fixed tray. With sorting enabled the arm picks red first, returns to a camera-clear pose, then locates green again and delivers it to its own bin.

**Milestone 6 · Two-color sorting.** The observer confirmed four placements across two scenes, including one GUI run. Duplicate colors and an unreachable red block each stopped before arm execution. [Two-terminal commands and results](docs/MILESTONE_06_VERIFICATION.md)

**Seed 26 follow-up.** Six fresh observed placements passed on the revised pads, three per GUI setting. One additional launch timed out before scene readiness. [Follow-up results and replay](docs/MILESTONE_05_VERIFICATION.md#december-13--seed-26-repeatability)

**Milestone 5 results.** An independent Gazebo observer verified a contact grasp, lift, carry and stable tray placement on seeds 25, 26 and 33. Minimum measured lift during carry ranged from 89.32 to 90.16 mm across the passing server-only runs. The report includes rejected plans and a GUI trial that exceeded the payload rotation limit. [Milestone 5 verification](docs/MILESTONE_05_VERIFICATION.md)

**Milestone 4 results.** Five seeded scenes produced all 15 expected blocks in four frames each (60 observations). The largest XY error was 2.86 mm and the largest yaw error was 0.084° modulo 180°. Five rendered calibration landmarks agreed with their projected locations to within 0.90 pixels. [Per-frame measurements](docs/evidence/milestone04-results.json)

## Run one camera-guided pick and place

From two sourced Ubuntu terminals in the checkout, launch a fresh scene in the first terminal and wait for `SCENE_READY`.

```bash
bash scripts/launch_workcell.sh gui:=false camera:=true localize:=true manipulate:=true seed:=25
```

In the second terminal run `bash scripts/run_pick_place.sh`. The client grasps the block using simulated pad contact. An independent Gazebo observer measures lift, retention, release and placement inside the tray. Use `gui:=true` to watch the robot. Stop the launcher with Ctrl+C before changing seeds. [Owner test and measured results](docs/MILESTONE_05_VERIFICATION.md)

## Sort red and green

For the GUI replay, use two sourced terminals as above. Wait for `SCENE_READY` between commands.

```bash
# Terminal 1
bash scripts/launch_workcell.sh gui:=true camera:=true localize:=true manipulate:=true sort:=true seed:=62
# Terminal 2
python3 scripts/verify_jaws.py --sort && bash scripts/run_pick_place.sh --sort
```

Look for `sort_complete`, two verified objects and `client_exit=0 observer_exit=0`. Use a fresh launch with `gui:=false` and `seed:=61` for the server-only scene. The 30-scene benchmark and release packaging remain future work.

## Run Milestone 4 localization

In two Ubuntu terminals, enter the project checkout and source `scripts/common.sh`. Start the workcell in the first terminal.

```bash
bash scripts/launch_workcell.sh camera:=true localize:=true seed:=25
```

After `SCENE_READY`, run the verifier in the second terminal. Expect `PASS` with red, green and blue poses in `base_link`. Press Ctrl+C in the first terminal to shut down the workcell.

```bash
python3 scripts/verify_localization.py --seed 25 --output logs/my-m4-25
```

[WSL setup, calibration and full verification procedure](docs/MILESTONE_04_VERIFICATION.md)

## Run the Milestone 3 camera

In each PowerShell window enter `wsl -d Ubuntu-24.04 -u ahadd --cd /home/ahadd/visionpick_ws`.
Source `scripts/common.sh` in both Ubuntu shells. In the first run
`bash scripts/launch_workcell.sh camera:=true seed:=7`. After SCENE_READY, run
`python3 scripts/verify_camera.py` in the second. The verifier writes raw.png,
overlay.png and result.json under logs/camera-check. The robot stays parked while
the detector measures red, green and blue rectangles in image pixels.

[Camera verification, repeat and empty-scene instructions](docs/MILESTONE_03_VERIFICATION.md).

## Run Milestone 2

In **Windows PowerShell**:

```powershell
wsl -d Ubuntu-24.04 -u ahadd --cd /home/ahadd/visionpick_ws
```

From the plain Ubuntu app (`jalal@JalalLaptop`), use
`wsl.exe -d Ubuntu-24.04 -u ahadd --cd /home/ahadd/visionpick_ws` instead.
In the resulting `ahadd` terminal:

```bash
source scripts/common.sh
python3 -m pytest -q
bash scripts/launch_workcell.sh
```

Wait for **SCENE_READY**. Open a second terminal, enter the same WSL workspace,
then run:

```bash
source scripts/common.sh
python3 scripts/verify_workcell.py
```

Expected: `negative_test`, three `executed` records (safe A, safe B, home), then
`PASS`. RViz shows the measured robot and the collision scene by default. These movements are larger than the Milestone 1 smoke motions.
Do not click Plan/Execute or run another motion client during verification:
the negative control temporarily removes only the fixture from MoveIt, never
executes that control plan, and restores the fixture before any motion.

Use `bash scripts/launch_workcell.sh gui:=false` to run the same real simulation
without windows. **Do not run both milestone launchers together.** Both share a
lock; the new launcher also rejects an existing world in the Gazebo partition.
Stop with **Ctrl+C in the launch terminal**. Its supervisor cleans up only its own
launch session; the upstream shutdown crash is not claimed fixed.

The worktable is a solid 0.8 × 1.2 × 0.3 m box beside the floor-mounted robot.
A 0.18 × 0.24 × 0.6 m fixture stands on it. Coordinates, frames and targets are in
[config/workcell.json](config/workcell.json); `world` and `base_link` coincide.
Readback verifies actual collision geometry, not just colored markers.

A failed verifier exits nonzero and records the reason without blind recovery.
After inspecting a failure, stop and relaunch to recreate the world and home pose.
Milestone 1 commands below remain available and also pass in the workcell from home.

## Run Milestone 1

Open **Windows PowerShell** from the Start menu and run:

```powershell
wsl -d Ubuntu-24.04 -u ahadd --cd /home/ahadd/visionpick_ws
```

The plain **Ubuntu** app opens a separate distribution with a different home
directory. From inside that app, enter `wsl.exe -d Ubuntu-24.04 -u ahadd --cd /home/ahadd/visionpick_ws`
first. Confirm `echo "$WSL_DISTRO_NAME"` prints `Ubuntu-24.04`.
Do not paste PowerShell's `wsl` command into Bash; use `wsl.exe` there.

**In that Ubuntu-24.04 terminal**, enter the project and source its environment.
Every new terminal needs both `cd ~/visionpick_ws` and `source scripts/common.sh`.
The runnable workspace is on the Linux filesystem; the Windows folder is only
a review snapshot:

```bash
cd ~/visionpick_ws
bash scripts/setup_dependencies.sh
source scripts/common.sh
bash scripts/check_environment.sh
python3 -m pytest -q
bash scripts/launch_simulation.sh
```

Leave the simulation terminal open. Open a **second Windows PowerShell** window,
run `wsl -d Ubuntu-24.04 -u ahadd --cd /home/ahadd/visionpick_ws`, then paste this complete block:

```bash
cd ~/visionpick_ws
source scripts/common.sh
bash scripts/check_ros_interfaces.sh
python3 scripts/verify_motion.py --mode direct
python3 scripts/verify_motion.py --mode moveit
python3 scripts/verify_motion.py --mode direct --return-home
```

Expected: the UR5e moves in Gazebo; all three movements in each full verification
run emit `verified`, followed by `PASS`. Each command exits nonzero on failure.
A successful action alone is insufficient: increasing joint timestamps, measured
motion, and settled final errors no greater than **0.02 rad** are required.

The scripts use ROS domain **73** and Gazebo partition **visionpick_m1** by default.
Use identical settings in every terminal. The launcher refuses an existing robot
stack in that domain. Never also start the official control-only launch.

The wrapper supervises the official combined launch with a project MoveIt configuration. To open the original interactive RViz panel for a separate manual Plan & Execute session, run

```bash
bash scripts/launch_simulation.sh interactive:=true
```

No colcon build is needed: official binary packages provide the robot and launch
files; our Python utilities run directly. `src/` is reserved for future packages.
When a real package is added, initialize rosdep if needed, run
`rosdep install --from-paths src --ignore-src --rosdistro jazzy -y`, then
`colcon build --symlink-install` and source `install/setup.bash`.

## Home and motion scope

Controller order is discovered, then checked against six actual joints:

`shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3` (each ends in `_joint`).

Documented startup home, radians: **[0, -1.57, 0, -1.57, 0, 0]**.
A full verification run captures the measured startup pose as its return target.
Pose A adds +0.10 rad to shoulder pan and +0.08 rad to wrist 3; Pose B subtracts
the same offsets from home. Direct segments last 6 seconds, with zero endpoint
velocity/acceleration. Peak acceleration is checked against live MoveIt limits
and capped at 0.1 rad/s² (also no more than 10% of the configured limit).
Segments undergo URDF soft-limit and sampled MoveIt collision
checks. This is a small empty-world smoke test, not a general manipulation planner.

The official SRDF calls its near-equivalent pose `up`. Its named `home` instead
sets wrist 1 to zero. Do not confuse these two definitions. `--return-home`
requests the documented startup pose, still rejecting any joint step over 0.25 rad.

For the RViz procedure and passive evidence recorder, see
[Milestone 1 verification](docs/MILESTONE_01_VERIFICATION.md).

## Architecture and roadmap

`MoveIt / verification client → FollowJointTrajectory → active scaled controller
→ gz_ros2_control → Gazebo UR5e → /joint_states and TF`.

| Milestone | Intended outcome | State |
|---|---|---|
| 1 | Reproducible UR5e + Gazebo + MoveIt, measured A/B/home | Published |
| 2 | Table, fixture, collision-aware execution and blocked-goal rejection | Published |
| 3 | Rendered RGB and colored-block detections in pixels | Published |
| 4 | Calibration and TF2 robot-base localization | Published |
| 5 | Single-block simulated contact grasp and placement | Published · [verification](docs/MILESTONE_05_VERIFICATION.md) |
| 6 | Multi-object sorting, placement verification and safe failures | Published · [verification](docs/MILESTONE_06_VERIFICATION.md) |
| 7 | Benchmark on at least 30 seeded scenes | Planned |
| 8 | Final demo, documentation and CI packaging | Planned |

Details: [architecture](docs/ARCHITECTURE.md), [roadmap](docs/ROADMAP.md),
[project status](docs/PROJECT_STATUS.md), [environment](docs/ENVIRONMENT.md).

## Evidence, limitations and publication

Compact observed numeric evidence is tracked in
[the milestone evidence directory](docs/evidence/).
Raw logs, screenshots, caches and videos are ignored. The measured tiny direct
controller errors reflect ideal simulated position control, not real-robot accuracy.

Use Ctrl+C in the launch terminal and wait for shutdown. Camera rendering still requires WSLg in the tested setup. Planning can reject candidates before execution. See the [startup and shutdown checks](docs/MILESTONE_06_VERIFICATION.md#reliability-follow-up). Contact and grasp measurements apply only to simulation. Follow the shutdown guidance in the environment document.

No license has been selected on the owner's behalf. No LICENSE file is included;
choose a license before inviting reuse. Upstream packages keep their own licenses.

The public repository is [jalal006/visionpick-robotic-manipulation](https://github.com/jalal006/visionpick-robotic-manipulation).
The default branch includes the Milestone 6 implementation and verification results. [Project status and published checkpoints](docs/PROJECT_STATUS.md)
