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

After `SCENE_READY`, paste this whole block in **tab 2** at the Ubuntu prompt. It loads ROS 2 Jazzy for that shell, checks jaw travel at the startup pose, and starts the observed cycle only if the jaw check succeeds.

```bash
source scripts/common.sh && python3 scripts/verify_jaws.py && bash scripts/run_pick_place.sh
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

## December 10 reachability and acceptance recheck

The opt-in tool and runtime from `2a59914` were already present. Revision `d36c4541c668b6fdac83f16de45335b904e9a0da` adds a standalone plan-only survey. This recheck used Ubuntu 24.04.5, Python 3.12.3, Gazebo Sim 8.15.0 and WSLg llvmpipe. No packages were changed. The raw environment, installed package versions, apt candidates and vendor launch arguments are in `logs/m5/dec10/environment`.

For the synthetic design probe, start a fresh empty manipulation launch in tab 1 and run the second block after `SCENE_READY` in tab 2.

```bash
bash scripts/launch_workcell.sh gui:=false camera:=true localize:=true manipulate:=true empty:=true seed:=25
```

```bash
source scripts/common.sh && python3 scripts/check_pick_reachability.py
```

Each target starts from the measured parked configuration. The open jaws and obstacles are included. The probe sends planning requests only and checks that the arm stayed parked. Exit 0 means the survey finished; individual candidates may be rejected. The console identifies the unique raw results directory.

| Synthetic TCP target in base_link (m) | Equivalent yaws | Observed planning result |
|---|---|---|
| (0.705, −0.190, 0.400), (0.730, −0.245, 0.400) | 50°/230°, 135°/315° respectively | Both orientations passed at each pregrasp corner |
| (0.7175, −0.2175, 0.310) | 50°/230° | Both direct plans from parked to pickup height were rejected by MoveIt (99999) |
| (0.520, −0.310), z = 0.407 and 0.317 | 50°/230° | Both orientations passed at tray clearance and release height |
| (1.050, −0.450, 0.400) | 50°/230° | Both orientations failed collision-free IK (−31) |

This survey corroborates the previously selected pickup region using representative samples. It ran after the original December 4 physics work and before the December 10 acceptance repeats. The runtime first moves to a staging pose, approaches above the camera target, and checks the short descent from that measured pregrasp. The observed cycles exercise that descent and the loaded carry.

| Fresh attempt | Independent outcome | Minimum lift (mm) | Maximum relative drift (mm) | Smallest wall margin after retreat (mm) |
|---|---|---:|---:|---:|
| dec10-pick-25 | PASS | 90.47 | 0.012 | 22.14 |
| dec10-pick-26 | PASS | 89.07 | 0.021 | 23.93 |
| dec10-pick-33-repeat | Contact lost after lift | — | — | — |
| dec10-pick-33 | Block is outside the tray or unsettled | — | — | — |

The direct and MoveIt M1 smoke motions and return-home check passed on the GUI launcher. Fresh WSLg server-only checks passed M2 fixture rejection and measured safe A/B/home, M3 seed 7 RGB, and M4 seed 25 with four advancing frames and three detections each. The 108 pytest cases passed with three upstream warnings. Empty perception and the injected unreachable goal each exited 1 with zero arm execution requests. Successful live commands exited 0. The evidence JSON contains all survey rows and the per-attempt feedback, final projected corners and verdicts. The December 5–6 results above remain the original acceptance record.

## December 10–11 revised gripper

Tested implementation `28862f0de8a091ba7ae2ac1372091090ab1a9f84`. On the earlier December 10 implementation, independent Gazebo measurements showed the first seed 33 block tipped onto its end just before descent into the tray. Its maximum relative drift through placement was 25.63 mm. The controller completed the sequence and the observer rejected the placement. In a separate fresh trial the controller stopped at lift with the jaws closed because it lacked fresh bilateral evidence at that instant. Independent measurements showed the block upright and elevated at shutdown.

The revised pads measure 40 × 8 × 65 mm and their centers extend another 4 mm towards the TCP. This increases contact coverage along the long and vertical faces. The arm waits at its settled lift pose for up to two wall seconds for a fresh bilateral-contact sample stamped at or after settling. The 116 mm TCP offset, 32 mm block width, seed list and scoring thresholds apply to both revisions.

| Fresh server-only seed | Observer result | Minimum carry lift (mm) | Max drift, grasp through settled placement (mm) | Min post-retreat wall margin (mm) | Stable window (s) |
|---|---|---:|---:|---:|---:|
| 25 | PASS | 90.16 | 0.013 | 21.00 | 1.02 |
| 26-repeat | PASS | 89.32 | 0.403 | 23.80 | 1.07 |
| 26 | Expected a valid plan for approach: 99999 | — | — | — | — |
| 33 | PASS | 89.81 | 0.025 | 23.84 | 1.12 |

The wall margin uses all eight projected corners over the entire post-retreat stability window. Through-placement drift compares measured block and pad poses in the pad frame. The raw per-cycle logs retain camera acquisition stamps, goals, measured joint and jaw feedback, scene readbacks, release, retreat and simulated elapsed time. The larger-pad survey and negative controls are recorded separately under `december_10_recheck.revised_gripper` in the evidence JSON.

On the revised model each sampled pickup or tray location admitted at least one of the two equivalent orientations. Seven of the twelve candidates passed. The camera outer corner failed IK twice. MoveIt rejected one orientation each at the near pregrasp corner, tray clearance and tray release. Both midpoint pickup-height plans passed. In the first revised seed 26 cycle MoveIt detected a pad/fixture intersection in the approach plan and stopped before arm execution. The fresh seed 26 repeat passed. A separate seed 26 WSLg GUI trial exceeded the 12° rotational-slip limit during lift/carry (20.72° measured). The evaluator returned exit 1.

A fresh WSLg GUI run on seed 25 passed on December 11. The observer measured 91.02 mm of lift and 0.030 mm of relative drift during carry. The 16-second recording is `logs/m5/dec10/seed25-demo-short.mp4`. Both GUI and server-only camera runs used WSLg software rendering. Display-free EGL remains unverified.

## Acceptance record

- [x] Jaw controller lifecycle, measured travel, flange/TCP transform and stationary arm check.
- [x] Camera-based targets and independently verified contact pickup and placement on seeds 25, 26 and 33.
- [x] Live empty scene and bounded injected unreachable goal with zero arm execution requests.
- [x] M1–M4 and Python regressions, WSLg GUI demonstration and server-only trials.
- [x] Reviewed README, architecture, status, roadmap, dependencies, gripper research, source layout, all earlier milestone reports, AGENTS.md and existing skills against the local implementation.
- [ ] Owner personal test and authorization to publish.
