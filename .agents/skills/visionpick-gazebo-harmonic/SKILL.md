---
name: visionpick-gazebo-harmonic
description: Launch or diagnose VisionPick’s Gazebo Harmonic workcell, scene geometry, readiness, and shutdown.
---

# Gazebo Harmonic workcell

Start `bash scripts/launch_workcell.sh gui:=false` from the configured checkout for headless operation. The default opens Gazebo and RViz. The wrapper checks the shared launch lock, ROS nodes and Gazebo world services before starting `scripts/workcell_process.py`. Inspect any reported conflict in the selected domain and partition. Stop your own launch with Ctrl+C. Wait for the scoped Gazebo stop request and ROS shutdown. Check launcher exit, child exits and lock release separately from the cycle verdict.

Trace the world from `config/workcell.json` through `scripts/workcell_logic.py` and `launch/workcell.launch.py` to the generated `logs/workcell.sdf`. The launch includes the official UR control wrapper with a custom world and launch/visionpick_moveit.launch.py using the installed UR MoveIt model with simulated time, once each. `scripts/workcell_scene.py` emits `SCENE_READY` after scene checks. For a mismatch, compare the live Gazebo poses and expanded SDF collision dimensions against the MoveIt readback in `scripts/workcell_runtime.py`. Keep object IDs stable across repeated additions.

Camera mode adds the Ogre2 Sensors system and one-way image/info bridge to the same server. Use camera:=true seed:=7. Server-only WSLg and display-free EGL are distinct modes.

The calibration:=true camera scene substitutes five different-sized landmarks for the evaluation blocks. For a frame mismatch, trace the SDF sensor gz_frame_id through the bridge and the configured mount through the two static transforms. Compare the landed pixel centroids with scripts/verify_calibration.py.

With camera, localization and manipulation enabled, confirm the dynamic block, fixed tray and both active trajectory controllers. The payload contact sensor supplies grasp feedback. Gazebo dynamic poses are reserved for the independent evaluator. Use a fresh launch per scene. With sort:=true verify two fixed bins, two dynamic bodies and separate payload_contacts_red and payload_contacts_green bridges. Keep the same world alive for both picks.
