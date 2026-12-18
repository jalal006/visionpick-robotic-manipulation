# VisionPick roadmap

Milestones 1–5 are published. Milestone 6 has local evidence for two colors and two bounded rejection cases.

1. **Simulation foundation — COMPLETE:** official UR5e, Jazzy, Harmonic,
   controllers, measured A/B/home motion, MoveIt and RViz execution.
2. **Tabletop workcell — COMPLETE:** canonical table/fixture geometry shared by
   Gazebo and MoveIt, safe trajectory execution, measured settling, blocked-goal
   rejection with a successful planning-only control case. Gripper research only.
3. **Rendered camera and image-space perception:** opt-in RGB, seeded rectangles,
   pixel centers and orientations. See [verification](MILESTONE_03_VERIFICATION.md).
4. **Camera geometry — published:** rendered landmark calibration and acquisition-time block localization in robot-base coordinates. See [verification](MILESTONE_04_VERIFICATION.md).
5. **Single-block grasp and place — published:** a project-owned parallel jaw tool, one dynamic block, a fixed tray and an independent evaluator. [Verification record](MILESTONE_05_VERIFICATION.md)
6. **Two-color sorting and safe failures — locally verified.** Red and green each have a fixed destination. Ambiguous and unreachable inputs stop the cycle. Recovery requires a fresh launch. [Verification](MILESTONE_06_VERIFICATION.md)
7. **Benchmark — PLANNED:** measure success, time and error across at least 30 seeded randomized scenes.
8. **Final packaging — PLANNED:** publish the reproducible demo, documentation and CI.
