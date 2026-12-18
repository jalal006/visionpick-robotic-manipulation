# VisionPick project status

## December 18 · Milestone 6 published

Tested implementation `fa7f8f39be8826031947ce6f3cb3b078c9413822` passed 125 pytest cases, both sorting scenes, both safe rejections and the M1–M5 regression checks. All ten final launchers exited cleanly. One lost discovery response recovered within the startup budget. MoveIt rejected one M5 approach and the checked alternate succeeded. [Replay and limitations](MILESTONE_06_VERIFICATION.md#reliability-follow-up)

The next checkpoint is the 30-scene benchmark. Only simulation has been tested. The observed runs do not establish a general success rate.

## December 18 · Initial Milestone 6 verification

Implementation `562f7cf1805737ccf14eb002e881e2561e549581` on `milestone-6` passed `python3 -m pytest -q` (121 tests) and fresh M1–M5 regression checks. The M4 launch needed one restart after a ROS response timeout before readiness.

With `camera:=true localize:=true manipulate:=true sort:=true`, run `python3 scripts/verify_jaws.py --sort && bash scripts/run_pick_place.sh --sort` after scene readiness. Seed 61 server-only and seed 62 GUI both produced two verified placements. Duplicate-color and unreachable scenes exited 1 with zero execution requests. [Commands, attempts and limits](MILESTONE_06_VERIFICATION.md)

GitHub main at inspection was `ebc6aeb`. Startup and shutdown required the follow-up above. The next planned measurement is the 30-scene benchmark.

## December 14 · Milestone 5 follow-up published

Revision `9b30067c228817c2a96bea507e34e12ee2b2d560` passed three observed seed 26 trials each with and without the GUI, server-only seeds 25 and 33, both negative controls, M1–M4 baselines and 109 pytest tests. One additional startup timed out before readiness. Startup reliability remains open. Replay with `bash scripts/run_pick_place.sh` after the jaw check in a fresh manipulation launch. The December 13 verification record is in `1d8031b`. [Commands and all attempts](MILESTONE_05_VERIFICATION.md#december-13--seed-26-repeatability)

## December 11 · Milestone 5 published

GitHub main includes the tested implementation `28862f0` and the verification record `a75c00b`. The next planned milestone is multi-object sorting and expanded failure handling. [Milestone 5 verification](MILESTONE_05_VERIFICATION.md)

## December 10–11 · Milestone 5 local recheck

On local implementation `28862f0de8a091ba7ae2ac1372091090ab1a9f84`, a fresh observed cycle passed for each of seeds 25, 26 and 33. Minimum measured carry lift ranged from 89.32 to 90.16 mm. Larger pads and a bounded wait for fresh bilateral contact were introduced after two earlier seed 33 failures. One revised seed 26 approach was rejected for fixture collision before execution. A separate seed 26 GUI cycle exceeded the observer’s 12° rotational-slip limit. These runs remain in the verification record.

The server-only owner command is `bash scripts/run_pick_place.sh` after a fresh manipulation launch reaches `SCENE_READY`. Both negative controls issued zero arm execution requests. All 108 pytest cases and fresh M1–M4 baselines passed. The baseline suite ran before the manipulation-only pad revision. Planning survey `d36c454` and the revised-tool survey both rejected the camera outer corner for lack of collision-free IK. GitHub main was `e5f8c8235e8e675ae7c28c18171bb3a3390cbbaf`. Publication was pending at the time of this recheck. [Commands and measured outcomes](MILESTONE_05_VERIFICATION.md#december-1011-revised-gripper)

## December 5–6 · Milestone 5 local verification

Local branch `milestone-5`, tested implementation `2a59914e4ca4f5f53b3d1e055e4ce0916de87c45`. Remote main was `e5f8c8235e8e675ae7c28c18171bb3a3390cbbaf` at verification. A dynamic block was picked from a camera-derived pose, carried using measured bilateral simulated contact and released inside the tray in each of the three declared scenes. The separate observer checked lift, retention, separation and final footprint. Empty and injected unreachable targets produced zero arm execution requests.

Run `python3 -m pytest -q`, then use a fresh manipulation launch and `bash scripts/run_pick_place.sh` for each seed. All 108 pytest cases passed in Ubuntu 24.04 with three protobuf deprecation warnings. Fresh M4 localization scored all 60 observations over five seeds. The largest XY and yaw errors were 2.855 mm and 0.083°. Five rendered landmarks had a maximum residual of 0.895 px. Camera seeds 7, 11 and 19 passed, with identical raw PNG hashes on the two fresh seed 7 launches. The first clipped launch timed out during scene setup. A fresh launch passed. The valid empty and clipped scenes passed, and both absent-stream verifiers timed out as expected. A fresh camera-disabled workcell passed fixture rejection and measured safe A, safe B and home. The original M1 launch passed the interface audit and direct, MoveIt and return-home motions.

Fresh bilateral contact can fail even with plausible jaw aperture. The client stops before lift in that case. In a controller-only seed 26 run, fresh bilateral evidence was unavailable after lift. The client stopped before carry and held the jaws closed. A separate seed 25 cycle ran to completion with the evaluator absent. The verification report retains failed and interrupted attempts. Publication was pending at this checkpoint. Multi-object sorting and expanded failure handling belong to Milestone 6. [Commands, limits, outcomes and demo](MILESTONE_05_VERIFICATION.md)

## November 28 · Milestone 4 published

Tested implementation `b3a1d44359c4249199a332873ebab8da3b4368f9`. Previous published baseline `a919871d9f64a24b00c3803b688449dc3ee6ded1`. The published checkpoint includes the repeat server-only verification recorded in `802af29`. Milestone 5 introduces the simulated gripper.

Five calibration landmarks gave a maximum residual of **0.8951 px** (rounded up). Seeds 25, 26, 28, 29 and 33 yielded **15/15 distinct blocks, 20/20 frames and 60/60 expected object observations**, with zero missing, duplicate, rejected or unexpected objects. Worst XY error was **2.856 mm** (rounded up), worst long-axis error **0.084°** (rounded up). The clipped-blue and empty runs each passed four advancing frames. The absent-stream check exited at the requested deadline. The existing seed 7 camera check passed and all 87 pytest cases passed in Jazzy.

The first camera-disabled motion regression rejected a candidate safe B path because of fixture contact. A fresh run passed the negative control and all three measured executions. The GUI demonstration ran under WSLg. See [verification and reproduction commands](MILESTONE_04_VERIFICATION.md) and [per-frame numeric evidence](evidence/milestone04-results.json).

A second November 28 run used WSLg server-only mode on all five evaluation seeds, including seed 25. The TF echo resolved, both controllers were active, and the MoveIt and scaled-controller trajectory actions were present. All 60 expected observations passed again. The first seed 7 camera launch timed out during ROS service setup before SCENE_READY. A fresh launch passed the camera check. Empty, clipped, absent-stream and fresh camera-disabled motion checks also passed. Numeric results are under `server_only_recheck` in the evidence file.

## Published Milestone 3 camera checkpoint

The Milestone 3 publication commit `a919871d9f64a24b00c3803b688449dc3ee6ded1` includes its direct parent, the tested implementation `f42de9a67624c8353a3238e27795befa104d22b6`. RGB, per-frame camera info, detections and overlays passed in WSLg GUI and server-only runs. Seeds 7, 11 and 19 yielded all nine expected blocks. Rebooting seed 7 reproduced the raw frame. Empty and absent-stream checks passed. Maximum annotation discrepancies were 1.24 pixels and 1.25 degrees. The suite passed 68 tests. See [commands and measurements](MILESTONE_03_VERIFICATION.md).

## Historical November 14 checkpoint

- **Project:** VisionPick — Autonomous Camera-Guided Robotic Manipulation.
- **Checkpoint:** 2026-11-14, Europe/Prague.
- **Verified milestone:** Milestone 2 COMPLETE locally; Milestone 1 remains functional.
- **Verified previous local and remote main commit:**
  `3586f036b765835145b11c70b849123a913b8455`.
- **Workspace:** `/home/ahadd/visionpick_ws`, WSL Ubuntu-24.04, user `ahadd`.
- **Repository:** https://github.com/jalal006/visionpick-robotic-manipulation
- The new final commit SHA and matching remote SHA are reported after publication,
  avoiding a self-referential commit in this file.

### Milestone 2 verification

A fresh GUI-enabled workcell launch passed geometry readback, idempotent planning
scene setup, collision-free home, safe A/B/home planning and execution, measured
settling and blocked-goal rejection. Both headless and GUI-enabled integration runs
passed. These were actual Gazebo physics/controller runs, not mocks.

**61 tests pass:** 21 existing tests and 40 new tests. Python compilation and shell
syntax checks pass. The original interface audit passed on the baseline and final
GUI workcell. Direct, MoveIt and return-home Milestone 1 smoke tests passed both in
the original empty world and with the workcell present.

Final run worst tracking error relative to the planned endpoint:
**8.82245577808749e-10 rad**, below 0.02 rad. These tiny errors reflect ideal simulated
position control, not real-robot accuracy. The planner's requested-target tolerance
is 0.001 rad. Thirteen of 21 straight-line samples between safe A and B collided;
the checked MoveIt detour executed successfully.

The blocked target collided with the fixture in explicit forearm/wrist contacts.
MoveIt returned action status 6 and generic OMPL FAILURE 99999, with zero trajectory
points. The same target was collision-free and planned successfully after removing
only the fixture from MoveIt. That control plan was never executed. The fixture
was restored and verified before motion.

Details: [verification](MILESTONE_02_VERIFICATION.md),
[compact evidence](evidence/milestone02-results.json),
[gripper research only](GRIPPER_FEASIBILITY.md).
Historical Milestone 1 reports and evidence are unchanged.

### Reproduce Milestone 2

In Windows PowerShell:

```powershell
wsl -d Ubuntu-24.04 -u ahadd --cd /home/ahadd/visionpick_ws
```

In the resulting Ubuntu terminal:

```bash
source scripts/common.sh
python3 -m pytest -q
bash scripts/launch_workcell.sh
```

Wait for SCENE_READY. In a second terminal entered through the same WSL command:

```bash
source scripts/common.sh
python3 scripts/verify_workcell.py
```

Use `gui:=false` on the launcher for headless physics. Stop the launch with Ctrl+C.
The plain Ubuntu app opens a different distribution/user; from that Bash shell,
use `wsl.exe` in place of PowerShell's `wsl`. Never run both milestone launchers.

### Milestone 2 scope and limitations

One solid worktable and one fixture, no camera, gripper, blocks, recognition,
sorting or AI. Collision sampling is discrete. Contact topics reported no
robot/workcell contacts; their silence alone is not the acceptance evidence.
WSLg software rendering and existing upstream name/sensor/shutdown warnings remain.
The supervisor contains its own leftover processes; it does not fix MoveIt's
destruction-time crash. No new dependency or global configuration was introduced.
No unrelated project was modified.

The verified test stack is shut down at the end of this task. Milestone 3 is next,
but no implementation was started. Portfolio claims can now include a simulated
UR5e tabletop workcell with collision-aware MoveIt execution, measured joint
feedback, and demonstrated blocked-goal rejection.
