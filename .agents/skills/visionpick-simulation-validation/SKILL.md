---
name: visionpick-simulation-validation
description: Run VisionPick’s simulation acceptance checks and distinguish live controller and collision evidence from saved-report regressions.
---

# Simulation validation

Use the two-terminal workcell procedure in `AGENTS.md`. `python3 -m pytest -q` exercises geometry, acquisition-time TF2 lookup with a local buffer, and saved evidence, including `tests/test_workcell_report.py`. A fresh integration result requires a new verifier run after `SCENE_READY`.

Read the run in sequence: the negative control demonstrates fixture-dependent rejection, then safe A, safe B and home each produce an `executed` event. Check final `PASS` and exit status. Look for advancing simulated timestamps, measured excursion and settled tracking error within 0.02 rad; Milestone 2 requires multiple fresh settled samples spanning at least 0.2 simulated seconds. Contact silence alone cannot establish collision-free execution. Planner point counts and wall times can vary.

For a Milestone 1 regression from home, use `python3 scripts/verify_motion.py --mode direct`, then `python3 scripts/verify_motion.py --mode moveit`, then `python3 scripts/verify_motion.py --mode direct --return-home`, sequentially in the sourced terminal. Compare observations with `docs/MILESTONE_01_VERIFICATION.md` or `docs/MILESTONE_02_VERIFICATION.md` as appropriate. A GUI demonstration, a headless run and historical evidence each support different claims. Keep the new run's raw results in `logs/`.

Camera acceptance compares live synchronized images, camera info, detections and overlays over seeded, repeated and empty launches. Verify the absent-stream timeout and rerun verify_workcell.py in a fresh camera-disabled stack. See docs/MILESTONE_03_VERIFICATION.md.

For Milestone 4, score all four matched frames per seed, report both distinct blocks and total observations, and retain failed motion attempts alongside any fresh retry. See docs/MILESTONE_04_VERIFICATION.md.

For Milestone 5 use the observed single-cycle runner on fresh seeds 25, 26 and 33. Require measured jaw feedback, contact acquisition, lift, carry retention, release, retreat and a passing independent Gazebo placement verdict. Check the empty and injected unreachable cases for zero arm execution requests. See docs/MILESTONE_05_VERIFICATION.md.

For Milestone 6 follow docs/MILESTONE_06_VERIFICATION.md. Check seeds 61 and 62, acquisition after clearance, selected-body contact, both final bin footprints and both process exits. Run the ambiguous and unreachable cases separately and count execution requests. Record startup timeouts separately from observed cycles.
