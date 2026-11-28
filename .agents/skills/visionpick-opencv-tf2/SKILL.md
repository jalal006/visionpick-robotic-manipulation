---
name: visionpick-opencv-tf2
description: Verify seeded rendered RGB and OpenCV image-space detections, and validate acquisition-time TF2 block localization.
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
scene generation and evaluation. The 2D detector reports pixels. The separate localizer uses live K/D and an exact-stamp optical-to-base TF2 lookup.

For a geometry change, launch camera:=true calibration:=true and run scripts/verify_calibration.py first. Check identified raw landmark centroids against projections (maximum 3 px). Then launch camera:=true localize:=true and use scripts/verify_localization.py for seeds 25, 26, 28, 29 and 33. Compare every frame against the 10 mm and 10 degree limits. Check clipped seed 3, the empty scene and the absent-stream deadline separately. Use docs/MILESTONE_04_VERIFICATION.md for exact commands, frames and height conventions. A successful tf2_echo only checks connectivity; keep the two-time TF fixture when changing stamp handling.
