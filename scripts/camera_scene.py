"""Seeded static perception scene. Gazebo camera looks along local +X."""
import json
import math
import random
import xml.etree.ElementTree as ET
from workcell_logic import ROOT, load_config, world_xml

COLORS = {'red':'0.9 0.015 0.015 1', 'green':'0.015 0.8 0.015 1', 'blue':'0.015 0.015 0.9 1'}


def layout(config, seed, empty=False):
    rng = random.Random(seed)
    radius = math.hypot(*config['block_size'][:2])/2
    margin = radius + config['clearance']
    xmin,xmax,ymin,ymax = config['bounds']
    objects = {o['id']:o for o in load_config()['objects']}
    table, fixture = objects['visionpick_table'], objects['visionpick_fixture']
    blocks = []
    for color in ([] if empty else COLORS):
        for _ in range(config['attempts']):
            x,y = rng.uniform(xmin,xmax),rng.uniform(ymin,ymax)
            if any(abs(p-center)+margin > size/2 for p,center,size in zip((x,y),table['pose'],table['dimensions'])):
                continue
            if all(abs(p-center) < size/2+margin for p,center,size in zip((x,y),fixture['pose'],fixture['dimensions'])):
                continue
            if any(math.hypot(x-b['x'], y-b['y']) < radius+margin for b in blocks):
                continue
            blocks.append(dict(color=color,x=x,y=y,yaw=rng.uniform(-math.pi,math.pi)))
            break
        else:
            raise ValueError('Cannot place separated blocks within configured bounds')
    return blocks


def generate(seed, empty, calibration=False, manipulate=False, sorting=False, case="normal"):
    config = json.loads((ROOT/'config/camera.json').read_text())
    workcell = load_config()
    if manipulate:
        from manipulation_scene import TASK, workcell as task_workcell
        workcell = task_workcell(sorting)
    root = ET.fromstring(world_xml(workcell))
    world = root.find('world')
    plugin = ET.SubElement(world,'plugin',filename='gz-sim-sensors-system',name='gz::sim::systems::Sensors')
    ET.SubElement(plugin,'render_engine').text='ogre2'
    def body(name, pose):
        model=ET.SubElement(world,'model',name=name)
        ET.SubElement(model,'static').text='true'
        ET.SubElement(model,'pose').text=' '.join(map(str,pose))
        return ET.SubElement(model,'link',name='body')
    camera=body('overhead', [*config['position'],*config['mount_rpy']])
    sensor=ET.SubElement(camera,'sensor',name='rgb',type='camera')
    for tag,value in [('topic','/visionpick/rgb'),('update_rate',config['rate']),('always_on','true'),('gz_frame_id',config['mount']+'_optical')]:
        ET.SubElement(sensor,tag).text=str(value)
    lens=ET.SubElement(sensor,'camera')
    ET.SubElement(lens,'horizontal_fov').text=str(config['horizontal_fov'])
    ET.SubElement(lens,'camera_info_topic').text='/visionpick/info'
    image=ET.SubElement(lens,'image')
    for key in ('width','height'):
        ET.SubElement(image,key).text=str(config[key])
    blocks=layout(config,seed,empty or calibration)
    if manipulate:
        rng = random.Random(seed)
        xmin,xmax,ymin,ymax = TASK["pick_bounds"]
        blocks = [] if empty else [dict(color="red", x=rng.uniform(xmin,xmax),
                                        y=rng.uniform(ymin,ymax), yaw=rng.uniform(-1.3,1.3))]
    if sorting and not empty:
        spec = json.loads((ROOT/'config/sorting.json').read_text())
        blocks = []
        rng = random.Random(seed)
        for color, region in spec['spawn'].items():
            x,y,yaw = (rng.uniform(*limits) for limits in region)
            if case == 'unreachable' and color == 'red':
                x = .99
            blocks.append(dict(color=color,x=x,y=y,yaw=yaw))
    table=next(o for o in workcell['objects'] if o['id']=='visionpick_table')
    z=table['pose'][2]+(table['dimensions'][2]+config['block_size'][2])/2
    if calibration:
        marks=json.loads((ROOT/'config/calibration_marks.json').read_text())
        for name, mark in marks.items():
            x, y, top = mark["point"]
            side = mark["side_m"]
            link=body(name,[x,y,top-.0005,0,0,0])
            visual=ET.SubElement(link,'visual',name='mark')
            box=ET.SubElement(ET.SubElement(visual,'geometry'),'box')
            ET.SubElement(box,'size').text=f"{side} {side} 0.001"
            material=ET.SubElement(visual,'material')
            for tag in ('ambient','diffuse','emissive'):
                ET.SubElement(material,tag).text='1 0 1 1'
    for b in blocks:
        link=body('block_'+b['color'],[b['x'],b['y'],z,0,0,b['yaw']])
        if manipulate:
            model = world.find("model[@name='block_"+b['color']+"']")
            model.find("static").text = "false"
            dims = config["block_size"]
            mass = 0.045
            inertial = ET.SubElement(link,"inertial")
            ET.SubElement(inertial,"mass").text = str(mass)
            tensor = ET.SubElement(inertial,"inertia")
            for axis,a,c in zip(("ixx","iyy","izz"),(1,0,0),(2,2,1)):
                ET.SubElement(tensor,axis).text = str(mass*(dims[a]**2+dims[c]**2)/12)
            collision=ET.SubElement(link,"collision",name="block_collision")
            box=ET.SubElement(ET.SubElement(collision,"geometry"),"box")
            ET.SubElement(box,"size").text = " ".join(map(str,dims))
            ode=ET.SubElement(ET.SubElement(ET.SubElement(collision,"surface"),"friction"),"ode")
            for tag in ("mu","mu2"): ET.SubElement(ode,tag).text="1.2"
            sensor=ET.SubElement(link,"sensor",name="payload_contacts",type="contact")
            ET.SubElement(ET.SubElement(sensor,"contact"),"collision").text="block_collision"
            ET.SubElement(sensor,"always_on").text="true"
        visual=ET.SubElement(link,'visual',name='block')
        box=ET.SubElement(ET.SubElement(visual,'geometry'),'box')
        ET.SubElement(box,'size').text=' '.join(map(str,config['block_size']))
        material=ET.SubElement(visual,'material')
        for tag in ('ambient','diffuse'):
            ET.SubElement(material,tag).text=COLORS['red' if case == 'ambiguous' else b['color']]
        ET.SubElement(material,'specular').text='0 0 0 1'
    (ROOT/'logs/camera-layout.json').write_text(json.dumps(dict(seed=seed,blocks=blocks),indent=2))
    return ET.tostring(root,encoding='unicode')
