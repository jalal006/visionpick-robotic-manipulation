# Milestone 3 · Rendered RGB and image-space detections

Run locally in Ubuntu-24.04 as ahadd. In PowerShell open each terminal with
`wsl -d Ubuntu-24.04 -u ahadd --cd /home/ahadd/visionpick_ws`. From the Ubuntu
app use `wsl.exe` in place of `wsl`. Source `scripts/common.sh` in each terminal.

Terminal 1:

```bash
source scripts/common.sh
bash scripts/launch_workcell.sh camera:=true seed:=7
```

Wait for SCENE_READY. Leave the robot parked during camera checks. Terminal 2:

```bash
source scripts/common.sh
ros2 topic info -v /visionpick/camera/image_raw
ros2 topic echo /visionpick/camera/camera_info --once
python3 scripts/verify_camera.py --output logs/my-seed7
```

Expect four increasing image timestamps with matching camera info, detection and
overlay headers, one red, one green and one blue rectangle per frame, then PASS.
Open raw.png and overlay.png in the output folder. Stop the launch with Ctrl+C.
For a fresh no-GUI run add `gui:=false` to the launcher. Repeat seed 7 the same
way. Other checked seeds are 11 and 19. For an empty table add `empty:=true`
to the camera launch and `--empty` to the verifier. With the simulator stopped,
`python3 scripts/verify_camera.py --timeout 2` should exit 1 after reporting
a missing stream. Use separate output folders to retain each run.

The camera at (0.87, -0.29, 0.96) m faces down. In the rendered image increasing
world Y goes left and increasing world X goes up. Comparing the seed manifest
to the visible colors checks handedness independently of the detector. The
Milestone 3 run used the frame `overhead_rgb` and reported detections in pixels.
The current camera publishes its images and calibration in `overhead_rgb_optical`.
With `localize:=true`, the localizer also publishes metric block poses in `base_link`.
[Milestone 4 verification](MILESTONE_04_VERIFICATION.md). The scene uses static visual blocks, matte colors, a bounded seeded
sampler and circumscribed-circle clearance around rotated rectangles. The
detector's only runtime inputs are the RGB topic and config/detector.json.
It thresholds HSV within a 12-pixel inset, opens masks with a 3×3 kernel, checks
contour area, fill and elongation, and excludes objects touching the ROI edge.
Reported angles are clockwise from image right, modulo 180°. Touching objects
whose silhouette resembles one valid rectangle can remain ambiguous.

The Jazzy camera bridge is one-way. Both endpoints use best-effort volatile QoS.
The 640×480 Ogre2 sensor targets 5 Hz of simulated time. WSLg supplies a display
even for server-only simulation. Inspection of the installed UR wrapper shows
gui:=false forwards -s -r -v 4 and the world filename. Display-free EGL was not
tested. The launch uses the same robot/controller and existing clock bridge.

Ubuntu 24.04.5, Python 3.12.3, ROS Jazzy, Harmonic Sim 8, UR simulation 2.5.0,
MoveIt 2.12.4 and gz_ros2_control 1.2.20. Local apt candidates matched installed
versions for ros_gz_bridge 1.0.24, cv_bridge 4.1.0, vision_msgs 4.1.1 and OpenCV
4.6.0. Setup reported all packages installed. Direct Python scripts follow the
existing workspace convention and run against the binary installation.

The original suite passed 61 tests. The original interface audit expects an RViz
node and exits early on that parameter in server-only mode. Controllers, actions,
clock, joint states and TF appeared before that step. The standalone workcell
verifier completed fixture rejection and three measured executions.

## Local camera results

Published baseline 6d67f29cd2c32e3fcf388ae763e87eab862cf1bc. Tested implementation
f42de9a67624c8353a3238e27795befa104d22b6. The 68-test suite passed in the Linux checkout.

| Run | Render mode | Detections per matched frame | Matched simulation Hz |
|---|---|---:|---:|
| Seed 7 | WSLg with GUI | 3 | 3.75 |
| Seed 11 | WSLg server only | 3 | 3.75 |
| Seed 19 | WSLg server only | 3 | 2.5 |
| Seed 7 reboot | WSLg server only | 3 | 3.75 |
| Empty | WSLg server only | 0 | 5.0 |

Each row includes four complete advancing stamp sets. The synchronization check
can skip frames. Gazebo advertised /visionpick/rgb and /visionpick/info. Both
bridged headers carried overhead_rgb. Observed focal lengths were 756.87 pixels
and the principal point was (320,240). The repeated seed produced identical layout
files and identical PNG bytes. The absent-stream check exited nonzero at its
two-second receive deadline.

For seeds 7, 11 and 19 the raw rendered frames were inspected separately from
the overlay. A center and two long-edge endpoints were marked by eye on each
block. Across nine rectangles the maximum center discrepancy was 1.237 px and
maximum modulo-180 angle discrepancy was 1.246 degrees. All nine passed the
10 px / 15 degree limits. The labels measure agreement with image annotations.
Per-object annotations, errors, frame hashes, intrinsics and timestamps are in
[evidence/milestone03-camera.json](evidence/milestone03-camera.json).
The original raw/overlay pairs are retained locally in logs/m3 under each run name.

A fresh camera-disabled workcell passed the motion regression after the camera
checks. The fixture blocked the negative goal and the three safe executions
settled. Milestone 3 was subsequently published on main at `a919871`, directly following the tested implementation `f42de9a`.

The complete interface audit also passed with RViz present in a fresh GUI launch.
The single-message ROS CameraInfo inspection returned from the live bridge.
