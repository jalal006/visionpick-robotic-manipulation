"""Compose installed Jazzy UR control and MoveIt launches, exactly once each."""
from pathlib import Path
import sys
import json
import math
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess, RegisterEventHandler
from launch.actions import OpaqueFunction
from launch_ros.actions import Node
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from workcell_logic import load_config, world_xml


def generate_launch_description():
    world = ROOT / "logs/workcell.sdf"
    world.parent.mkdir(exist_ok=True)
    def configure(context):
        manipulate = LaunchConfiguration("manipulate").perform(context) == "true"
        localize = LaunchConfiguration("localize").perform(context) == "true"
        calibration = LaunchConfiguration("calibration").perform(context) == "true"
        camera = LaunchConfiguration("camera").perform(context) == "true"
        sorting = LaunchConfiguration("sort").perform(context) == "true"
        case = LaunchConfiguration("sort_case").perform(context)
        if sorting and not manipulate or case != 'normal' and not sorting:
            raise ValueError("Sorting requires manipulate:=true and sort:=true")
        if manipulate and (not camera or not localize or calibration):
            raise ValueError("Manipulation requires camera and localization in a normal scene")
        if LaunchConfiguration("camera").perform(context) == "false":
            if localize or calibration:
                raise ValueError("Enable camera:=true for localization or calibration")
            world.write_text(world_xml(load_config()))
            return stack(False, False)
        from camera_scene import generate
        world.write_text(generate(int(LaunchConfiguration("seed").perform(context)),
                                  LaunchConfiguration("empty").perform(context) == "true", calibration, manipulate, sorting, case))
        config=json.loads((ROOT/'config/camera.json').read_text())
        mount=config['mount']
        def fixed(parent, child, xyz, rpy):
            values=dict(zip(('x','y','z','roll','pitch','yaw'), [*xyz,*rpy]))
            args=[item for key,value in values.items() for item in ('--'+key,str(value))]
            return Node(package='tf2_ros', executable='static_transform_publisher',
                        name=child+'_publisher', arguments=args+['--frame-id',parent,'--child-frame-id',child])
        nodes = [
            fixed('world',mount,config['position'],config['mount_rpy']),
            fixed(mount,mount+'_optical',[0,0,0],[-math.pi/2,0,-math.pi/2]),
            Node(package="ros_gz_bridge", executable="parameter_bridge", parameters=[
                {"config_file": str(ROOT/"config/camera_bridge.yaml"), "use_sim_time": True}]),
            ExecuteProcess(cmd=["python3", str(ROOT/"scripts/detect_blocks.py")], output="screen"),
        ]
        if localize:
            nodes.append(ExecuteProcess(cmd=["python3", str(ROOT/"scripts/localize_blocks.py"),
                                             "--ros-args","-p","use_sim_time:=true"],output="screen"))
        return nodes + stack(manipulate, sorting)
    def include(package, filename, arguments):
        path = Path(get_package_share_directory(package)) / "launch" / filename
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items())
    def stack(manipulate, sorting):
        control = {"ur_type":"ur5e", "world_file":str(world), "launch_rviz":"false",
                   "gazebo_gui":LaunchConfiguration("gui")}
        extra = []
        if manipulate:
            from manipulation_scene import controller_file, robot_description
            controllers = controller_file()
            control.update(description_file=robot_description(controllers), controllers_file=controllers)
            for color in (["red", "green"] if sorting else ["red"]):
                contact_topic = f"/world/visionpick_workcell/model/block_{color}/link/body/sensor/payload_contacts/contact"
                suffix = "_"+color if sorting else ""
                extra.append(Node(package="ros_gz_bridge", executable="parameter_bridge",
                                  name="payload_contact_bridge"+suffix,
                                  arguments=[contact_topic+"@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts"],
                                  remappings=[(contact_topic, "/visionpick/payload_contacts"+suffix)],
                                  parameters=[{"use_sim_time": True}]))
            extra.append(Node(package="controller_manager", executable="spawner",
                              arguments=["jaw_controller","-c","/controller_manager",
                                         "--controller-manager-timeout","90"]))
        setup = ExecuteProcess(cmd=["python3", str(ROOT / "scripts/workcell_scene.py"), *(["--manipulate"] if manipulate else []), *(["--sort"] if sorting else [])], output="screen")
        def checked_setup(event, context):
            if event.returncode != 0:
                raise RuntimeError('Workcell scene setup failed; see WORKCELL SCENE FAILED above')
            return []
        return [include("ur_simulation_gz", "ur_sim_control.launch.py", control),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(str(ROOT/'launch/visionpick_moveit.launch.py')),
                    launch_arguments={'launch_rviz': LaunchConfiguration('gui')}.items()),
                *extra, RegisterEventHandler(OnProcessExit(target_action=setup,on_exit=checked_setup)), setup]
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("camera", default_value="false", choices=["true","false"]),
        DeclareLaunchArgument("empty", default_value="false", choices=["true","false"]),
        DeclareLaunchArgument("calibration", default_value="false", choices=["true","false"]),
        DeclareLaunchArgument("manipulate", default_value="false", choices=["true","false"]),
        DeclareLaunchArgument("localize", default_value="false", choices=["true","false"]),
        DeclareLaunchArgument("sort", default_value="false", choices=["true","false"]),
        DeclareLaunchArgument("sort_case", default_value="normal", choices=["normal","ambiguous","unreachable"]),
        DeclareLaunchArgument("seed", default_value="7"),
        OpaqueFunction(function=configure),
    ])
