---
name: visionpick-opencv-tf2
description: Verify seeded rendered RGB and OpenCV image-space detections, and plan future calibrated TF2 localization.
---

# Overhead camera and block perception

Source scripts/common.sh in the canonical WSL workspace. Launch one stack with
`bash scripts/launch_workcell.sh camera:=true seed:=7`. Wait for SCENE_READY,
then run `python3 scripts/verify_camera.py` in the second sourced terminal.
Inspect raw.png, overlay.png and result.json. The verifier matches advancing
stamps across raw RGB, camera info, detections and overlay. See
docs/MILESTONE_03_VERIFICATION.md for WSLg no-GUI, repeat-seed, empty-scene and
absent-stream commands. Inspect actual Gazebo topics and ROS QoS when diagnosing
stream failures. Use a separate output directory for each recorded run.

Maintain the detector input boundary. The node receives only camera images and
config/detector.json. Evaluate pixel centers and long-edge angles (clockwise,
modulo 180 degrees) against independently marked raw frames. Keep manifests in
scene generation and evaluation. Current outputs use pixels. Future robot-base
localization requires calibrated geometry and TF2 at the image stamp.
