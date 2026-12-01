# Milestone 4 · Rendered pixels to a pose in the UR5e base

## Try one scene

Open **two PowerShell tabs**. In each, enter the Linux checkout, then source the project environment in the resulting Bash shell.

```powershell
wsl -d Ubuntu-24.04 -u ahadd --cd /home/ahadd/visionpick_ws
```

```bash
source scripts/common.sh
```

In tab 1 start the camera and localizer. The default opens Gazebo and RViz. Add `gui:=false` for WSLg server-only rendering.

```bash
bash scripts/launch_workcell.sh camera:=true localize:=true seed:=25
```

Wait for `SCENE_READY`. In tab 2 run the verifier. Expect `PASS` and four advancing acquisitions with one red, green and blue pose each. This check observes a stationary workcell.

```bash
python3 scripts/verify_localization.py --seed 25 --output logs/my-m4-25
cat logs/my-m4-25/result.json
ros2 topic echo /visionpick/localization/detections_3d --once
ros2 topic echo /visionpick/camera/camera_info --once
ros2 run tf2_ros tf2_echo base_link overhead_rgb_optical
```

Press Ctrl+C in tab 2 to stop the continuous TF echo, then Ctrl+C in tab 1 to stop the stack. Wait for the launcher to exit before starting another scene. The echo checks connectivity. The verifier matches input and output headers by acquisition time. A separate pytest fixture inserts two different dated transforms into a TF2 buffer and checks which position is published.

## Repeat acceptance locally

Start a fresh launch for each seed and scene. Run the listed verifier in the second sourced terminal. For the absent-stream case, stop the seed 7 launch first. Replace N in both commands with the same numeric seed. Compact measurements from the implementation run are in [the evidence file](evidence/milestone04-results.json).

| Case | Arguments to scripts/launch_workcell.sh | Verifier in tab 2 |
|---|---|---|
| Fixed evaluation | `gui:=false camera:=true localize:=true seed:=N` | `python3 scripts/verify_localization.py --seed N --output logs/my-m4-N` for N = 25, 26, 28, 29, 33 |
| Landmark calibration | `gui:=false camera:=true calibration:=true` | `python3 scripts/verify_calibration.py` |
| Valid empty | `gui:=false camera:=true localize:=true empty:=true seed:=25` | `python3 scripts/verify_localization.py --seed 25 --empty --output logs/my-m4-empty` |
| Clipped blue | `gui:=false camera:=true localize:=true seed:=3` | `python3 scripts/verify_localization.py --seed 3 --clipped blue --output logs/my-m4-clip` |
| Camera regression | `gui:=false camera:=true seed:=7` | `python3 scripts/verify_camera.py --output logs/my-m4-camera7` |
| Absent stream | Stop the seed 7 camera launch and keep its generated layout | `python3 scripts/verify_localization.py --seed 7 --timeout 2 --output logs/my-m4-absent` must exit 1 at its receive deadline |
| Motion regression | `gui:=false` | `python3 scripts/verify_workcell.py` must reject the fixture target and execute safe A, safe B and home |

Run `bash scripts/check_environment.sh` and `python3 -m pytest -q` in a sourced shell. Use `bash scripts/check_ros_interfaces.sh` on a GUI launch, which includes RViz. Each shell must use the same project ROS domain and Gazebo partition. The live runs used WSLg. Display-free EGL was outside this verification.

## Geometry and limits

Gazebo uses the position and RPY in `config/camera.json` for its overhead sensor. The launch uses the same pose for `world → overhead_rgb`, followed by the fixed REP-103 rotation to `overhead_rgb_optical`. The installed sensor honors the SDF `gz_frame_id` tag through the existing bridge. RGB, CameraInfo, overlay and 2D detections share this optical frame. In the verified workcell, world and base_link coincide. The similarly named base_link_inertia has a half turn about Z. Image-right is base −Y, image-down is −X and optical-forward is −Z.

The virtual camera supplies raw 640 × 480 plumb-bob calibration. The localizer validates K, D, image dimensions, ROI and binning, undistorts pixels, and transforms each ray with the acquisition-time TF. The block top is 0.320 m above the base origin (table top 0.300 m plus block height 0.020 m). Intersecting the center ray and long-axis endpoint rays gives the XY center and yaw. The published 66 × 32 × 20 mm box center is at z = 0.310 m. Its +X follows the long edge, +Z is up, and yaw has 180° symmetry. These measurements apply to the configured planar table and uniform, separated static blocks.

The calibration-only scene renders five magenta squares. Their unique side lengths identify landmarks by measured component area independently of the projected coordinates. The verifier compares the measured raw centroids against the known top-center coordinates projected with live TF, K and D. Normal scenes contain markerless blocks. No calibration correction is fitted on the evaluation scenes.

The localizer consumes only matched 2D detections, CameraInfo and TF. It holds up to 16 acquisition stamps, expires pending pairs on a one-second wall deadline, and clears pending state on a simulated clock rewind. Invalid or ambiguous detections invalidate the frame. A valid empty acquisition yields a stamped empty array. The evaluator alone compares observations to the generated reference layout. For the clipped case it also checks that the blue pixels reach the detector ROI boundary and that the other two blocks are localized.

## Runtime and baseline

On November 28 the Linux checkout and remote main agreed at `a919871d9f64a24b00c3803b688449dc3ee6ded1`. Its parent is the published Milestone 3 implementation `f42de9a67624c8353a3238e27795befa104d22b6`. Before localization changes, 68 tests passed. A fresh seed 7 GUI launch passed the ROS interface audit and the original synchronized camera verifier.

Ubuntu 24.04.5 used Jazzy, Gazebo Harmonic 8, Python 3.12.3 and WSLg llvmpipe. Installed binaries included UR simulation 2.5.0, MoveIt 2.12.4, gz_ros2_control 1.2.20, ros_gz_bridge 1.0.24, cv_bridge 4.1.0, vision_msgs 4.1.1, TF2 Python 0.36.23 and OpenCV 4.6.0. Both installed UR launch files exposed the UR5e argument. The project wrapper runs the UR control and MoveIt launches and supplies the generated workcell world. The interface audit covered controllers, actions, clock, joint states and both TF topics. Audit logs, launch arguments and package versions are under `logs/m4/`.

The WSLg GUI demonstration on seed 25 captured the running Gazebo window in `logs/m4/gui.png`. The live topic samples and connectivity probe are in `logs/m4/demo3d`, `logs/m4/info` and `logs/m4/echo`. Raw images and process logs remain in the ignored logs directory.

During the first camera-disabled motion run, MoveIt's solution validation detected wrist_3_link contact with the fixture at points 91–93 of the proposed safe B trajectory. It rejected that trajectory before execution. A fresh launch with the same settings passed the fixture negative control, then measured safe A, safe B and home. The largest settled joint error on the passing run was 1.28 × 10⁻⁹ rad. Both attempts are recorded in the evidence.
