# VisionPick roadmap

Milestones 1–3 are published. Milestone 4 is local pending owner verification.

1. **Simulation foundation — COMPLETE:** official UR5e, Jazzy, Harmonic,
   controllers, measured A/B/home motion, MoveIt and RViz execution.
2. **Tabletop workcell — COMPLETE:** canonical table/fixture geometry shared by
   Gazebo and MoveIt, safe trajectory execution, measured settling, blocked-goal
   rejection with a successful planning-only control case. Gripper research only.
3. **Rendered camera and image-space perception:** opt-in RGB, seeded rectangles,
   pixel centers and orientations. See [verification](MILESTONE_03_VERIFICATION.md).
4. **Camera geometry — verified locally:** rendered landmark calibration and acquisition-time block localization in robot-base coordinates. See [verification](MILESTONE_04_VERIFICATION.md).
5. **Gripper and grasp/place — PLANNED:** validate a simulated two-finger gripper,
   objects, contact or an explicitly validated attachment constraint, approach,
   retreat, collision-aware transport, release and placement checks.
6. **Multi-object sorting and safe failures — PLANNED:** coordinate perception, grasping, placement checks and bounded recovery.
7. **Benchmark — PLANNED:** measure success, time and error across at least 30 seeded randomized scenes.
8. **Final packaging — PLANNED:** publish the reproducible demo, documentation and CI.
