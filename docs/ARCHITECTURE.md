# VisionPick architecture

## Milestone 6 · Two sequential contact placements

```mermaid
flowchart TD
    Config[sorting.json] -->|Spawn regions and seed input| World[camera_scene.py]
    Config -->|Bin centers| Boxes[manipulation_scene.py]
    Boxes --> World
    Boxes --> Scene[MoveIt planning scene]
    World --> Sim[Gazebo blocks and bins]
    Sim -->|RGB| Vision[OpenCV and stamped TF2 localization]
    Vision -->|Detection3DArray| Gate[Four fresh frames]
    Gate -->|Both colors| Red[Pick red and place in red bin]
    Red --> Clear[Retreat and camera-clear motion]
    Clear -->|Discard prior observations| Gate
    Gate -->|Fresh green after clearance| Green[Pick green and place in green bin]
    Red --> Cycle[Shared checked motion and jaw cycle]
    Green --> Cycle
    Cycle <-->|World and attached boxes| Scene
    Cycle -->|Arm and jaw actions| Sim
    Sim -->|Selected block contacts and measured joints| Cycle
    Sim -->|Both block poses and pad poses| Observer[Passive bin verification]
    Cycle -->|Stamped events| Observer
```

`sort:=true` adds two payloads to the manipulation mode. The generator alone samples pickup regions. The client uses the ordered bin mapping and camera observations on `/visionpick/localization/detections_3d` with sensor-data QoS. It installs both camera-derived boxes as `red_payload` and `green_payload`. The ROS bridges publish `/visionpick/payload_contacts_red` and `/visionpick/payload_contacts_green`. Both pad pairs must name the selected body in a single sample. Loss of bilateral evidence for 400 ms of simulation time while carrying stops the cycle.

Each selected target gets a collision-aware `/compute_ik` preflight before approach. The pickup IK guess favors the elbow branch used at staging. Plans start at measured joints. The cycle below checks each trajectory and verifies occupancy before execution. Only the selected box attaches in MoveIt. The other remains in the world. The client restores the estimated world box at release, then expands it after retreat to cover arbitrary planar yaw and 18 mm center error. After red, the measured TCP returns to (0.47, −0.32, 0.56) m. Four new frames must contain only green in the pickup view. Its refreshed pose replaces the prior estimate.

The observer reads `/world/visionpick_workcell/dynamic_pose/info` and scores both models independently through the final sample. It uses no control channel. [Sorting checks and failure modes](MILESTONE_06_VERIFICATION.md)

## Milestone 5 · From a camera observation to a measured placement

```mermaid
flowchart TD
    RGB[Rendered overhead RGB] --> Detector[OpenCV detector]
    Detector --> Localizer[Acquisition-stamped TF2 localization]
    Localizer -->|Detection3DArray in base_link| Client[pick_place.py]
    Client -->|IK and plan only| Planner[MoveIt and planning scene]
    Planner -->|Trajectory| Check[Sample path validity and limits]
    Check -->|Approved trajectory| Execute[ExecuteTrajectory]
    Execute --> Arm[Scaled arm controller]
    Client -->|FollowJointTrajectory| Jaws[Jaw controller]
    Arm --> Sim[Gazebo UR5e and dynamic block]
    Jaws --> Sim
    Sim -->|Stamped bilateral pad contacts| Bridge[ros_gz_bridge]
    Bridge -->|/visionpick/payload_contacts| Client
    Sim -->|Joint feedback| Client
    Client -->|Apply and read back payload geometry| Planner
    Client -->|Cycle event log| Eval[verify_pick_place.py]
    Sim -->|Independent block and pad poses| Eval
    Eval --> Verdict[Placement verdict]
```

The manipulation launch extends the installed UR model with a palm, two prismatic slides and a fixed `grasp_tcp`. Both slides use one `/jaw_controller/follow_joint_trajectory` goal. The six-joint arm group plans to `tool0`. The client derives the wrist pose from live forward kinematics and the desired top-down TCP pose. Four consistent observations establish one pickup target. The target stays fixed after acquisition. Only the evaluator reads Gazebo dynamic pose ground truth.

`config/manipulation.json` declares pickup bounds, seeds, tray geometry and evaluation tolerances. The client adds a camera-derived world collision box, requires fresh bilateral contact and measured aperture, attaches the box in MoveIt, and reads it back before lift. The block remains subject to DART contact and gravity. At release the client reopens the jaws and restores the world box from the commanded placement estimate. Only specific payload contact pairs are allowed during grasp and placement. Planning, execution, settling or scene failures stop the cycle. The observer measures the actual released block footprint and stability during retreat. [Run procedure and evidence](MILESTONE_05_VERIFICATION.md)

After lift settles, the arm holds position for up to two wall seconds while the client waits for a new bilateral contact sample. Both pad/block pairs must appear in one message with a fresh simulation timestamp. A timeout ends the trial with the held state recorded. The standalone `check_pick_reachability.py` survey sends plan-only requests from the parked configuration using synthetic TCP targets and the live tool model. The observed picking cycle uses the camera target.

The seed 26 follow-up models each pad as a backing with two separated contact surfaces. The contact subscriber identifies each pad by its scoped link name across its collision shapes. At the staging approach, unsuccessful MoveIt planning can trigger one additional round of equivalent yaw candidates, up to four planning attempts total. Each candidate passes the same checks before execution. The runner records both process exit codes in the trial directory.

## Milestones 3 and 4 · From rendered pixels to a robot-base pose

The arm stays parked while the overhead camera observes the worktable. Enabling
`camera:=true` adds the Gazebo RGB sensor, a one-way ROS bridge and the OpenCV
detector. Adding `localize:=true` starts the node that estimates metric block poses.

```mermaid
flowchart LR
    Camera[Gazebo overhead camera] --> Bridge[ros_gz_bridge]
    Bridge -->|Raw RGB image| Detector[detect_blocks.py]
    Detector -->|Oriented 2D boxes| Localizer[localize_blocks.py]
    Bridge -->|CameraInfo| Localizer
    TF[TF2 at image acquisition] --> Localizer
    Localizer -->|Detection3DArray in base_link| Poses[Stamped block poses]
```

**Image-space detection.** The bridge publishes raw RGB on
`/visionpick/camera/image_raw` and calibration on `/visionpick/camera/camera_info`.
For each detected color, OpenCV fits an oriented rectangle to the block pixels.
The detector publishes these boxes on `/visionpick/detections` with the source
image header. It also publishes an annotated image for inspection.

**Frames and timing.** The Gazebo sensor and the static TF chain
`world → overhead_rgb → overhead_rgb_optical` use the mount pose from
`config/camera.json`. The localizer pairs detections and CameraInfo by exact,
nonzero acquisition stamp and optical frame, then requests the transform into
`base_link` at that stamp. It buffers up to 16 acquisitions while waiting for
inputs or TF, expires pending entries after one second of wall time, and clears
pending state when simulated time moves backward.

**Metric pose.** Using the live camera intrinsics and distortion coefficients,
the localizer back-projects the box center and two long-axis endpoints. Their
rays intersect the configured block-top plane at 0.320 m. The two endpoints
give the long-axis yaw, which is equivalent under a 180° rotation. The output
on `/visionpick/localization/detections_3d` gives each block's color, dimensions
and geometric center at 0.310 m, stamped in `base_link` at image acquisition.

A valid empty detection produces a stamped empty array. An invalid or ambiguous
frame is discarded. The evaluation verifier compares the poses against the seeded
scene layout. The running localizer relies on camera observations, TF and the
configured table and block dimensions. [Calibration and verification procedure](MILESTONE_04_VERIFICATION.md)

## Milestone 2 workcell

`config/workcell.json` defines the axis-aligned boxes once. The local workcell
launch generates an ignored SDF world and includes the installed UR control launch
with its supported `world_file` argument and the project MoveIt launch once each.
The M2 workcell adds no allowed collisions. Both launchers use the same private
session supervisor and controller discovery routine. Only the read-only
`/controller_manager/list_controllers` discovery request retries after a lost
response, within a single 60-second budget.

`workcell_scene.py` waits for controller activation, discovers the live SRDF arm
group and planning frame, confirms the world-to-base transform, reads live Gazebo
geometry, and applies stable ADD IDs to MoveIt. Applying twice must produce the
same readback. IDs are `visionpick_table` and `visionpick_fixture`. A failed scene
initializer terminates the new launch with a startup error.

```mermaid
flowchart LR
    Config[Canonical workcell JSON] --> World[Generated Gazebo world]
    Config --> Scene[MoveIt collision objects]
    World --> Gazebo[Gazebo UR5e and static workcell]
    Scene --> Plan[MoveGroup plan_only]
    Plan --> Checks[Limits and sampled collision checks]
    Checks --> Execute[MoveIt ExecuteTrajectory]
    Execute -->|FollowJointTrajectory| Controller[Scaled joint trajectory controller]
    Controller --> Gazebo
    Gazebo --> Feedback[Joint feedback and TF]
    Feedback --> Verify[Settling and measured-state checks]
    Gazebo --> Contacts[Contact topics and advancing clock]
    Contacts --> Verify
```

The new verifier reuses the existing Gazebo-only hardware guard, controller and
limit discovery, feedback ordering, freshness checks and logging. It requests 5%
velocity/acceleration scaling, validates returned derivatives and samples trajectory
segments at no more than 0.01 rad per joint. It executes that exact checked trajectory
through `/execute_trajectory`. Success requires measured motion, three fresh settled
samples spanning 0.2 simulation seconds, and error at most 0.02 rad relative to the
planned endpoint. Measured states are checked again at 0.01-rad displacement
intervals. These are discrete checks, not mathematically continuous collision detection.

The blocked target stays inside joint limits. State validity must identify the
fixture, planning must fail with no trajectory, and the same target must become
valid and plan successfully with only the fixture removed. That counterfactual plan
is never executed. Restoration is in a finally block and read back before motion.

Gazebo `scene/info` supplies live model poses; `generate_world_sdf` with expanded
includes supplies collision shapes omitted by the visual scene message. Synchronous
Gazebo queries use a short-lived helper interpreter to avoid blocking transport13
Python subscription callbacks. Contact publishers are discovered and monitored.
Harmonic publishes only nonempty contact sets, so clock liveness is checked separately;
zero contact messages alone do not prove collision freedom.

The workcell supervisor starts ROS in a private Linux session. Ctrl+C requests
normal shutdown, then cleans up remaining members of that session, checking process
start times before signalling. It contains leftovers without a global process-name kill;
the historical upstream destruction-time crash remains a limitation.

## Preserved Milestone 1 foundation

The official `ur_simulation_gz/ur_sim_moveit.launch.py` includes Gazebo control
and takes `launch/visionpick_moveit.launch.py` via `moveit_launch_file`. Both
launch paths use the installed `ur_moveit_config` model, limits and controller
configuration. The UR5e instance and semantic model share the name `ur`.
The project selects OMPL and simulated time. RViz monitors the live scene
by default. Use `interactive:=true` for the vendor MotionPlanning display.

```mermaid
flowchart LR
    MoveIt[MoveIt move_group] -->|/monitored_planning_scene| RViz[RViz PlanningScene]
    Manual[Optional MotionPlanning panel] --> MoveIt
    Client[verify_motion.py] --> MoveIt
    Client --> Action[FollowJointTrajectory]
    MoveIt --> Action
    Action --> Controller[scaled_joint_trajectory_controller]
    Controller --> Plugin[gz_ros2_control GazeboSimSystem]
    Plugin --> Gazebo[Gazebo Harmonic UR5e]
    Gazebo --> Plugin
    Plugin --> JS[joint_state_broadcaster]
    JS --> Feedback["/joint_states"]
    Feedback --> Client
    Feedback --> MoveIt
    Feedback --> RSP[robot_state_publisher]
    RSP --> TF[TF and TF static]
    Clock[Gazebo clock bridge] --> MoveIt
    Clock --> Client
```

Actual discovered endpoints:

- Controller manager: `/controller_manager`.
- Active controllers: `joint_state_broadcaster` and
  `scaled_joint_trajectory_controller` (`ur_controllers/ScaledJointTrajectoryController`).
- Active action: `/scaled_joint_trajectory_controller/follow_joint_trajectory`,
  type `control_msgs/action/FollowJointTrajectory`.
- MoveIt group: `ur_manipulator`; action `/move_action`; validity service
  `/check_state_validity`.
- Gazebo world/model: `empty` / `ur`; loaded hardware plugin:
  `gz_ros2_control/GazeboSimSystem`.
- RViz node: `/rviz2_moveit`, not `/rviz2`.

The unscaled action may appear in the ROS graph because MoveIt creates clients for
both configured controllers. An action name alone does not prove an active server.
The verifier queries controller lifecycle state, reads the actual controller joint
order, then checks the matching server. Joint-state order differs from controller
order and is explicitly remapped by name.

`verify_motion.py` has two execution modes. Direct mode sends bounded quintic joint
segments; MoveIt mode requests planning and execution with `plan_only=False`.
The direct verifier reads the live
`robot_description_planning.joint_limits.<joint>.max_acceleration` parameters
from move_group and bounds peak quintic acceleration by
`10/sqrt(3) * abs(delta) / duration²`, no greater than
`min(0.1, 0.1 * configured_limit)` rad/s². These are configured planning limits,
not manufacturer torque-derived physical guarantees.
Both sample joint feedback independently, reject stale/nonfinite data, require
movement and final settling, log timestamps and errors, and return nonzero on
failure. Direct motion also samples 21 intermediate states through MoveIt's
collision checker; this is not continuous collision checking.

Simulation-only checks require the live URDF's Gazebo hardware plugin, advancing
simulation time and fresh feedback. Independent Gazebo model/link queries in the
verification record distinguish these results from RViz-only animation. The passive
GUI observer sends no robot commands.

No middleware/global shell settings, shared ROS installation source, or other
project source was modified. Package installation used apt, without removing or
upgrading existing packages in the requested install operations.
