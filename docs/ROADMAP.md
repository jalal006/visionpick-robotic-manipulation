# VisionPick roadmap

Milestones 1–4 are published. The local Milestone 5 branch adds single-block pick and place. Owner testing precedes publication.

1. **Simulation foundation — COMPLETE:** official UR5e, Jazzy, Harmonic,
   controllers, measured A/B/home motion, MoveIt and RViz execution.
2. **Tabletop workcell — COMPLETE:** canonical table/fixture geometry shared by
   Gazebo and MoveIt, safe trajectory execution, measured settling, blocked-goal
   rejection with a successful planning-only control case. Gripper research only.
3. **Rendered camera and image-space perception:** opt-in RGB, seeded rectangles,
   pixel centers and orientations. See [verification](MILESTONE_03_VERIFICATION.md).
4. **Camera geometry — published:** rendered landmark calibration and acquisition-time block localization in robot-base coordinates. See [verification](MILESTONE_04_VERIFICATION.md).
5. **Single-block grasp and place — local:** a project-owned parallel jaw tool, one dynamic block, a fixed tray and an independent evaluator. [Verification record](MILESTONE_05_VERIFICATION.md)
6. **Multi-object sorting and safe failures — PLANNED:** coordinate perception, grasping, placement checks and bounded recovery.
7. **Benchmark — PLANNED:** measure success, time and error across at least 30 seeded randomized scenes.
8. **Final packaging — PLANNED:** publish the reproducible demo, documentation and CI.
