# Milestone 6 · Sorting red and green

Initial local verification on December 18, 2026 used implementation `562f7cf1805737ccf14eb002e881e2561e549581` on `milestone-6`. The [attempt ledger](evidence/milestone06-results.json) preserves development failures, startup status, measured results, commands and exit codes. The two declared scenes provide targeted coverage. The benchmark has not started.

## Reliability follow-up

The published implementation was tested at `fa7f8f39be8826031947ce6f3cb3b078c9413822`. [Full follow-up record](evidence/milestone06-reliability.json) includes the held-object stop on `8373bc8`, the GUI pass on that revision and every final run. The initial observations below remain historical.

| Final check | Outcome |
|---|---|
| `python3 -m pytest -q` | 125 passed, three dependency deprecation warnings |
| Server 61 and GUI 62 | Both exit codes zero per scene, four verified contact placements |
| Ambiguous and unreachable | Expected exit 1 each, zero arm execution requests |
| M5 seed 26 twice | Both observed cycles passed |
| M4 seed 25 and M3 seed 7 | Both passed on first launch |
| M2 and M1 | Fixture rejection, measured A/B/home, GUI interfaces and direct/MoveIt/return-home passed |
| Shutdown | All ten launchers exited zero. Every launched child finished cleanly. Both locks released. |

The four final placements had at least 88.487 mm lift, at most 0.994 mm drift and at most 0.345° relative rotation (rounded). Both observer verdicts reproduced from the samples through each scoring cutoff. The first server trial on the preceding revision stopped held before green carry. During the final server replay the bridge twice delivered green contact 1 ms ahead of the ROS clock. The client now waits up to 400 ms for a valid timestamp while enforcing the existing loss deadline. It never accepts a future or stale sample.

During M3, ROS reported a lost controller-list response. The bounded read retry succeeded without restarting the scene. The M2 blocked goal and one M5 pad/fixture approach produced planner error messages. Neither rejected trajectory executed. The M5 alternate passed 536 state checks before execution, and a fresh repeat passed without a planner error. These results cover the tested scenes and default RViz monitor. The optional interactive panel was outside this final matrix. See [environment notes](ENVIRONMENT.md#project-launch-and-shutdown).

## Replay

In **each** of two PowerShell tabs enter the Linux checkout.

```powershell
wsl -d Ubuntu-24.04 -u ahadd --cd /home/ahadd/visionpick_ws
```

In each Ubuntu shell run `source scripts/common.sh`. Keep domain 73 and Gazebo partition `visionpick_m1` consistent. Use one launcher and one motion client. In tab 1 run one of these commands per fresh scene.

```bash
# Server-only
bash scripts/launch_workcell.sh gui:=false camera:=true localize:=true manipulate:=true sort:=true seed:=61
# GUI, after stopping the previous launch
bash scripts/launch_workcell.sh gui:=true camera:=true localize:=true manipulate:=true sort:=true seed:=62
```

Wait for `SCENE_READY`. In tab 2 run the following once.

```bash
python3 scripts/verify_jaws.py --sort && bash scripts/run_pick_place.sh --sort
```

Expect jaw `PASS`, two `scene_acquired` and `cycle_complete` events, then `sort_complete`. Require observer `PASS` with red and green results and `client_exit=0 observer_exit=0`. The printed `logs/pick-place-*` directory holds cycle.jsonl, truth.json, verdict.json and exit-status.txt. The observer subscribes before motion. Hidden poses never enter the client.

Press Ctrl+C in tab 1 and wait for shutdown after each scene. Inspect any failure before relaunching. If `holding=true`, leave the jaws alone and reset the entire scene. Never resume mid-cycle. A failure before readiness has no placement outcome.

## Live rejection cases

For each case use a fresh server-only seed 61 launch above with the indicated extra argument in tab 1. After readiness run the same direct client in tab 2 for either case.

```bash
log=$(mktemp -d logs/rejection-XXXXXX)/cycle.jsonl
python3 scripts/pick_place.py --sort --log "$log"
echo "client_exit=$?"
grep -c '"event": "execute_requested"' "$log"
```

Both should report exit 1 and print count 0. Grep itself exits 1 on zero matches.

- `sort_case:=ambiguous` renders both blocks red. Duplicate hypotheses cause the localizer to drop the frame. Expect `No stable fresh unique camera target` at acquisition after a 12-second wait budget.
- `sort_case:=unreachable` moves the red model to x = 0.99 m in the scene generator. The live observation was x = 0.988805 m. IK returned −31 at both pregrasp yaws. Expect `No reachable pickup orientation` at preflight. Neither test injected a pose into control.

The detector filters clipped, poorly filled and implausibly shaped contours. A merged or missing class cannot supply the required pair. Each window needs four unique, advancing frames with the expected classes, size, base frame, position and yaw. A gap over 300 ms restarts the window. No stale first-pick pose can supply the second grasp.

## Independent measurements

| Seed and mode | Block | Minimum lift mm | Drift mm | Rotation ° | Stable after retreat s |
|---|---|---:|---:|---:|---:|
| 61 server | Red | 90.740 | 0.465 | 0.387 | 54.509 |
| 61 server | Green | 88.682 | 0.092 | 0.294 | 1.058 |
| 62 GUI | Red | 89.003 | 0.056 | 0.238 | 57.409 |
| 62 GUI | Green | 89.241 | 0.866 | 0.182 | 1.230 |

All four used physical pad contact in simulation. MoveIt attachment represents collision geometry only. Limits remain 55 mm minimum lift, 8 mm drift, 12° rotation, 18 mm center error, full footprint inside the assigned tray, at most 1 mm center movement during at least 0.6 s of stability, and at least 55 mm retreat. The evaluator measures retreat before subsequent motion and checks the first block through the end of the second placement.

Seed 61 settled clear at 91.040 s and used a green frame at 91.800 s. Seed 62 settled clear at 85.273 s and used 86.200 s. Maximum observer sample gaps were 55 and 57 ms respectively. Some camera frames expired during GUI motion. Both acquisition windows passed.

## Development and regressions

- Initial main `ebc6aeb` passed 109 tests and a fresh M5 seed 26 cycle. The empty M5 plan-only survey probed two yaw choices at two heights for each candidate pickup and bin. Thirteen of 16 synthetic paths passed. Two MoveIt rejections and a sampled pad/tray collision produced no execution. The second bin was prospective during screening. Both actual bins were present and read back for sorting trials.
- The first sorting trial stopped on incomplete perception. The diagnostic action-list command used an unsupported `--no-daemon` flag. A separate live subscription saw only red. Moving the spawn regions inward restored both detections. In the next trial green reached lift but the carry plan intersected the fixture with the forearm. The client stopped held, without executing that plan. The new green region reduces extension and the pickup IK guess favors the staging elbow branch. The duplicate case passed before and after that adjustment.
- `python3 -m pytest -q` passed 121 tests including synthetic stale, duplicate, missing, mixed-contact, occupancy, wrong-bin and late-displacement cases. M5 seed 26 passed again with the original launcher and jaw/runner commands. M4 initially hit a ROS response timeout before readiness. A fresh seed 25 launch passed four frames with `python3 scripts/verify_localization.py --seed 25 --output logs/m6/localization`. M3 seed 7 passed `python3 scripts/verify_camera.py --output logs/m6/camera`. Camera-disabled `python3 scripts/verify_workcell.py` passed fixture rejection and A/B/home. The M1 GUI interface audit, direct, MoveIt and return-home commands passed. See the [README](../README.md) for preserved launch states.
- Startup reliability was open at this checkpoint. During shutdown some MoveIt and RViz processes exited with −11 and Gazebo sometimes needed SIGTERM. After cleanup both locks were free and no project nodes or Gazebo world remained.

## Runtime and review

Ubuntu 24.04.5 WSL2, Python 3.12.3, ROS 2 Jazzy, Gazebo 8.15.0, UR simulation 2.5.0, MoveIt 2.12.4, RViz 14.1.24, controller manager 4.48.1, gz_ros2_control 1.2.20, ros_gz_bridge 1.0.24, TF2 ROS 0.36.23 and cv_bridge 4.1.0 used installed binaries. Both modes used WSLg. Display-free EGL remains unverified. Local logs in `logs/m6/` include the environment audit, installed launch arguments for control and MoveIt with UR5e support, controller discovery and per-launch output.

The scaled arm and jaw controllers were active. Both FollowJointTrajectory actions had one server. The joint state publisher, MoveGroup and ExecuteTrajectory actions, IK, state validity, apply and get scene services were present. The architecture and current usage guidance were reviewed against these interfaces. Historical M1–M5 reports and gripper research remain dated evidence.
