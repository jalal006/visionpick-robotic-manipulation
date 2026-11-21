# VisionPick roadmap

Milestones 1 and 2 are published. Milestone 3 is local pending owner testing.

1. **Simulation foundation — COMPLETE:** official UR5e, Jazzy, Harmonic,
   controllers, measured A/B/home motion, MoveIt and RViz execution.
2. **Tabletop workcell — COMPLETE:** canonical table/fixture geometry shared by
   Gazebo and MoveIt, safe trajectory execution, measured settling, blocked-goal
   rejection with a successful planning-only control case. Gripper research only.
3. **Rendered camera and image-space perception:** opt-in RGB, seeded rectangles,
   pixel centers and orientations. See [local results](MILESTONE_03_VERIFICATION.md).
4. **Camera geometry — PLANNED:** calibrate intrinsics/extrinsics and validate
   timestamped TF2 localization in robot-base coordinates.
5. **Gripper and grasp/place — PLANNED:** validate a simulated two-finger gripper,
   objects, contact or an explicitly validated attachment constraint, approach,
   retreat, collision-aware transport, release and placement checks.
6. **Autonomous sorting — PLANNED:** explicit task state machine linking perception,
   planning, grasping and visual placement verification.
7. **Failure recovery — PLANNED:** bounded retries for stale images, misses,
   failed plans and incorrect placement, with recorded outcomes.
8. **Benchmark and release — PLANNED:** at least 30 seeded randomized scenes,
   success/time/error metrics, reproducible demo and honestly scoped portfolio claims.
