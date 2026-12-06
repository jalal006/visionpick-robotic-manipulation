# Milestone 5 · One camera-guided pick and place

## Owner test

Open two PowerShell tabs. In **each** tab, enter the Linux checkout, then source the project environment in Bash.

```powershell
wsl -d Ubuntu-24.04 -u ahadd --cd /home/ahadd/visionpick_ws
```

```bash
source scripts/common.sh
git branch --show-current
```

The local milestone branch is `milestone-5`. Start **tab 1** with the following command. Change `gui:=false` to `gui:=true` for Gazebo and RViz.

```bash
bash scripts/launch_workcell.sh gui:=false camera:=true localize:=true manipulate:=true seed:=25
```

After `SCENE_READY`, use **tab 2**. The first command checks the jaw travel while the arm is at its startup pose. The second starts an independent Gazebo observer, waits for its first samples, and runs one cycle.

```bash
python3 scripts/verify_jaws.py
bash scripts/run_pick_place.sh
```

Expect a jaw `PASS`, then an `acquired` record with a recent camera stamp. The robot approaches the block, descends, closes the fingers, lifts, carries the block over the tray, lowers it, opens, and retreats. The controller prints `cycle_complete`. The observer prints a separate JSON verdict with `"status": "PASS"`, measured lift, drift, retreat and final block position. Both programs must exit zero. The first line of the runner names a unique `logs/pick-place-*` directory holding `cycle.jsonl`, `truth.json` and `verdict.json`.

Press Ctrl+C in tab 1 and wait for launch shutdown. Repeat from a **fresh** launch for seeds **26** and **33**. A failed trial produces a nonzero exit. Inspect the first failure and reset by relaunching. If a failure occurs while holding the block, leave the jaws in their current state until reset.

## Negative controls

For the **empty** case, add `empty:=true` to a fresh seed 25 manipulation launch. In tab 2 run:

```bash
log=$(mktemp -d logs/empty-XXXXXX)/cycle.jsonl
python3 scripts/pick_place.py --log "$log"
```

Expect exit 1 and `No stable fresh unique camera target`. For the **injected unreachable** case, start a fresh non-empty seed 25 launch and use:

```bash
log=$(mktemp -d logs/unreachable-XXXXXX)/cycle.jsonl
python3 scripts/pick_place.py --inject-unreachable --log "$log"
```

Expect a fresh observation, an `injected_unreachable` record for [3, 0, 1] m, bounded IK rejection, `FAIL` and exit 1. In either case `grep -c '"event": "execute_requested"' "$log"` must print **0**. These direct client commands also work without the independent observer. The client creates its log exclusively.

## What qualifies as a pick

The project-owned tool has two separately actuated prismatic fingers on a common trajectory action. Each slide has 30 mm of travel. At 24 mm per slide the nominal opening is 64 mm. The target block is 66 × 32 × 20 mm, mass 45 g, with box inertia about its center and friction coefficients of 1.2 for the block and pads. Both Gazebo and MoveIt receive the extended robot geometry. The TCP is 116 mm along tool0 +Z from the flange origin. The original six-axis arm controller remains active.

The camera supplies four advancing stable red detections in `base_link`. The controller freezes one pre-pick snapshot, selects a top-down TCP pose using the measured long-axis yaw and live tool offset, and checks collision-free IK and planned trajectories. It requires bilateral pad contact and measured aperture before attaching a collision box in MoveIt. The Gazebo block stays dynamic throughout the cycle. Gazebo contact supports and carries it. MoveIt's attachment represents its occupied volume for planning. No simulator attachment constraint or force sensor is used.

The declared pickup region spans x = 0.705–0.730 m and y = −0.245 to −0.190 m. The tray center is [0.52, −0.31] m, with a 140 × 120 mm interior, an 8 mm wall thickness, a 25 mm wall height and a 6 mm floor. The worktable surface is at z = 0.300 m. The client requests 90 mm lift clearance.

The independent observer reads Gazebo poses for the block and both pads. It checks at least 55 mm of lift throughout carry, at most 8 mm relative translation and 12° relative rotation through lift and carry. After release it checks separation as the tool retreats, a final center within 18 mm of the destination, every projected block corner inside the tray, the bottom within 2 mm of the tray floor, and at least 0.6 seconds of stable observations. These criteria and the three evaluation seeds were declared before the formal runs. [Task configuration](../config/manipulation.json)

## December 5–6 local evidence

Tested implementation `2a59914e4ca4f5f53b3d1e055e4ce0916de87c45`, local branch `milestone-5`. Published baseline `e5f8c8235e8e675ae7c28c18171bb3a3390cbbaf`. Lengths below come from the read-only Gazebo observer, except for the pickup coordinates and yaw supplied by the camera.

| Seed | Camera XY (m) | Camera yaw (°) | Minimum lift during carry (mm) | Maximum relative drift (mm) | Final center error (mm) | Retreat (mm) | Sim time (s) |
|---|---|---:|---:|---:|---:|---:|---:|
| 25 | 0.7168, -0.1952 | 51.2 | 90.03 | 0.035 | 4.00 | 89.83 | 59.92 |
| 26 | 0.7258, -0.2341 | 136.1 | 89.54 | 0.044 | 3.91 | 90.24 | 51.36 |
| 33 | 0.7214, -0.2112 | 47.2 | 90.93 | 0.412 | 2.32 | 90.15 | 71.26 |

Each listed cycle met the same contact, release, footprint and stability criteria. The initial actuation audit found both slide position interfaces claimed, one jaw action server and the expected 116 mm flange-to-TCP distance. A separate seed 26 WSLg GUI run on precursor revision `9612131` passed with measured lift of 88.96 mm. The edited local recording is `logs/m5/demo-short.mp4` (16 seconds). To capture a new run, start the GUI launch, frame the UR5e and tray in Gazebo, start a window recording, run the cycle in tab 2, and stop recording after the independent verdict. The video combines excerpts of the real GUI with event labels from that same run.

**Failed and interrupted trials.** An early seed 25 approach intersected the fixture in the checked plan and stopped before execution. A staging pose resolved that path. An early scene update redundantly removed the payload on attachment and stopped before lift. The client now lets MoveIt transfer the world object and checks the resulting attachment. Startup testing caught a controller-readiness race and an injected trial caught a scene frame mismatch. A launch attempted during shutdown was refused by the ownership guard. The original formal seed 25 and first December 5 seed 33 stopped after closing because fresh bilateral contact evidence was missing. The first December 4 seed 26 trial ended before an observer verdict. The seed 33 failed trial measured 31.99 mm jaw opening. A closed aperture alone cannot establish contact eligibility. A diagnostic seed 33 run reproduced the failure. A separate subscriber saw simultaneous left and right pad contacts while the client missed them. An additional seed 25 attempt also stopped on the original gate. The revised client receives one-way bridged, stamped contact samples on `/visionpick/payload_contacts`. Both pad/block pairs must appear in one fresh sample. The current evidence demonstrates successful cycles on the declared scenes and a real contact-acquisition failure mode. It gives no benchmark success-rate estimate.

**Controller-only trials on the final revision.** Seed 25 reached `cycle_complete` without an evaluator process. A separate seed 26 trial stopped after a settled lift with `Contact lost after lift` and `holding: true`. The client kept the jaws closed and issued no carry request. These controller-only runs supply no independent placement measurement. The three observed runs in the table each have their own placement verdict.

**Regression checks.** The original launcher, camera-disabled motion, five-seed localization suite and first camera seed 7 ran on `9612131`. The final revision changes only the manipulation-mode contact path and its test. All 108 pytest cases passed in Ubuntu 24.04 with three protobuf deprecation warnings. Fresh M4 localization scored all 60 observations over five seeds. The largest XY and yaw errors were 2.855 mm and 0.083°. Five rendered landmarks had a maximum residual of 0.895 px. Camera seeds 7, 11 and 19 passed, with identical raw PNG hashes on the two fresh seed 7 launches. The first clipped launch timed out during scene setup. A fresh launch passed. The valid empty and clipped scenes passed, and both absent-stream verifiers timed out as expected. A fresh camera-disabled workcell passed fixture rejection and measured safe A, safe B and home. The original M1 launch passed the interface audit and direct, MoveIt and return-home motions.

The JSON evidence includes the attempt ledger, per-segment trajectory check counts, settled joints, stamped grasps, jaw feedback, scene readbacks, independent measurements and package versions. The full trial logs are retained under ignored `logs/`. The December 4 baseline used 87 pytest cases and the existing localization, camera and motion checks. [Compact local evidence](evidence/milestone05-results.json)

## Owner interface audit

With a fresh manipulation launch ready, run these read-only commands in tab 2 before the cycle.

```bash
ros2 control list_controllers -c /controller_manager
ros2 control list_hardware_interfaces
ros2 action list -t
ros2 action info /jaw_controller/follow_joint_trajectory
timeout --signal=INT 4 ros2 run tf2_ros tf2_echo flange grasp_tcp
```

Look for active arm and jaw controllers, both slide position commands claimed, one jaw action server and a transform translation of [0, 0, 0.116] m. The timeout deliberately stops the continuous TF display. The jaw check commands 24, 7 and 24 mm on each slide, giving nominal empty apertures of 64, 30 and 64 mm. During pickup the client commands 4 mm per slide and verifies a contact-limited aperture of 26–39 mm. The independent Gazebo observer starts first in the normal runner. To run the controller alone from a fresh non-empty scene, use `python3 scripts/pick_place.py --log "$(mktemp -d logs/solo-XXXXXX)/cycle.jsonl"`; expect `cycle_complete` and exit zero. The measured placement verdict requires the observed runner.

## Acceptance record

- [x] Jaw controller lifecycle, measured travel, flange/TCP transform and stationary arm check.
- [x] Camera-based targets and independently verified contact pickup and placement on seeds 25, 26 and 33.
- [x] Live empty scene and bounded injected unreachable goal with zero arm execution requests.
- [x] M1–M4 and Python regressions, WSLg GUI demonstration and server-only trials.
- [x] Reviewed README, architecture, status, roadmap, dependencies, gripper research, source layout, all earlier milestone reports, AGENTS.md and existing skills against the local implementation.
- [ ] Owner personal test and authorization to publish.
