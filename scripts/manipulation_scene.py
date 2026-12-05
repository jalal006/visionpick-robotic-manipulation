"""Static task geometry and the simulation-only manipulation launch inputs."""
from pathlib import Path
import json
import yaml
from workcell_logic import ROOT, load_config

TASK = json.loads((ROOT / "config/manipulation.json").read_text())


def workcell():
    config = load_config()
    x, y = TASK["tray_center"]
    width, depth = TASK["tray_inner"]
    wall, height, floor = (TASK[k] for k in ("wall_thickness", "wall_height", "floor_thickness"))
    table = next(obj for obj in config['objects'] if obj['id'] == 'visionpick_table')
    top = table['pose'][2] + table['dimensions'][2]/2

    def box(name, size, center):
        config["objects"].append(dict(id="visionpick_tray_"+name, dimensions=size,
            pose=[*center, 0, 0, 0], color=[0.35, 0.35, 0.35, 1.0]))

    box("floor", [width+2*wall, depth+2*wall, floor], [x, y, top+floor/2])
    for sign, side in ((1,"positive"),(-1,"negative")):
        box("x_"+side, [wall, depth+2*wall, height],
            [x+sign*(width+wall)/2, y, top+floor+height/2])
        box("y_"+side, [width, wall, height],
            [x, y+sign*(depth+wall)/2, top+floor+height/2])
    return config


def controller_file():
    from ament_index_python.packages import get_package_share_directory
    source = Path(get_package_share_directory('ur_simulation_gz'))/'config/ur_controllers.yaml'
    config = yaml.safe_load(source.read_text())
    config['controller_manager']['ros__parameters']['jaw_controller'] = {
        'type': 'joint_trajectory_controller/JointTrajectoryController'}
    config['jaw_controller'] = {'ros__parameters': {
        'joints':['left_slide','right_slide'], 'command_interfaces':['position'],
        'state_interfaces':['position','velocity'], 'state_publish_rate':50.0}}
    path = ROOT/'logs/manipulation-controllers.yaml'
    path.write_text(yaml.safe_dump(config))
    return str(path)


def robot_description(controllers):
    """Expand the vendor arm and register the two pads on its one Gazebo system."""
    import xacro
    import xml.etree.ElementTree as ET
    source = ROOT/'config/parallel_jaw.urdf.xacro'
    robot = ET.fromstring(xacro.process_file(str(source), mappings={
        'name':'ur', 'ur_type':'ur5e', 'safety_limits':'true',
        'simulation_controllers':controllers}).toxml())
    arm = robot.find("ros2_control[@name='ur']")
    jaws = robot.find("ros2_control[@name='VisionPickJaws']")
    if arm is None or jaws is None:
        raise RuntimeError("Unexpected ros2_control schema")
    arm.extend(jaws.findall('joint'))
    robot.remove(jaws)
    path = ROOT/'logs/manipulation.urdf'
    ET.ElementTree(robot).write(path, encoding='unicode')
    return str(path)
