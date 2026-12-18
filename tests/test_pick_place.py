import math
from pathlib import Path
import sys
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from manipulation_scene import TASK, workcell
from pick_geometry import StableTarget, wrist_goal
from verify_pick_place import evaluate

SIZE=[.066,.032,.02]


def observation(stamp,yaw=.4):
    result=Detection3DArray()
    result.header.frame_id='base_link'
    result.header.stamp.sec,result.header.stamp.nanosec=divmod(stamp,10**9)
    obj=Detection3D(header=result.header)
    obj.bbox.size.x,obj.bbox.size.y,obj.bbox.size.z=SIZE
    p=obj.bbox.center.position
    p.x,p.y,p.z=.715,-.215,.31
    q=obj.bbox.center.orientation
    q.w,q.z=math.cos(yaw/2),math.sin(yaw/2)
    hit=ObjectHypothesisWithPose()
    hit.hypothesis.class_id='red'
    obj.results=[hit]
    result.detections=[obj]
    return result


@pytest.mark.parametrize('bad',['empty','duplicate','stale','zero','frame','dims','orientation','nan','rewind'])
def test_fresh_stable_target_and_rejection(bad):
    target=StableTarget(SIZE,TASK['pick_bounds'])
    now=10**9
    for i in range(4):
        now+=200_000_000
        target.observe(observation(now,.4+(i%2)*math.pi),now)
    assert target.get(now)
    assert not target.get(now+10**9)
    now+=200_000_000
    msg=observation(now)
    obj=msg.detections[0]
    if bad=='empty': msg.detections=[]
    if bad=='duplicate': msg.detections.append(obj)
    if bad=='stale': now+=10**9
    if bad=='zero': msg.header.stamp.sec=msg.header.stamp.nanosec=0
    if bad=='frame': msg.header.frame_id='world'
    if bad=='dims': obj.bbox.size.z=.05
    if bad=='orientation': obj.bbox.center.orientation.x=.7
    if bad=='nan': obj.bbox.center.position.z=float('nan')
    if bad=='rewind': now=1
    target.observe(msg,now)
    assert target.get(now) is None


def test_tcp_transform_with_rotated_mount():
    rel=Rotation.from_euler('y',.3)
    offset=np.array([.01,0,.116])
    tcp=[.72,-.21,.31]
    wrist,quat=wrist_goal(tcp,.72,offset,rel)
    rot=Rotation.from_quat(quat)
    assert wrist+rot.apply(offset)==pytest.approx(tcp)
    assert (rot*rel).apply([0,0,1])==pytest.approx([0,0,-1])
    assert (rot*rel).apply([1,0,0])==pytest.approx([math.cos(.72),math.sin(.72),0])


def test_tray_extents():
    boxes=workcell()['objects']
    assert len(boxes)==7
    assert len({b['id'] for b in boxes})==7
    floor=next(b for b in boxes if b['id']=='visionpick_tray_floor')
    assert floor['pose'][2]+floor['dimensions'][2]/2==pytest.approx(.306)


def trial():
    names=['acquired','grasp','lift','carry','release','retreat','cycle_complete']
    events=[dict(event='settled' if k in ('lift','carry','retreat') else k,label=k,
                 sim_ns=i*10**9) for i,k in enumerate(names,1)]
    samples=[]
    for i in range(91):
        t=i/10
        x,y,z=.72,-.21,.31
        if t>=2:
            z+=.09*min(1,t-2)
        if t>=3:
            u=min(1,t-3)
            x-=.20*u
            y-=.10*u
        if t>=4:
            z-=.084*min(1,t-4)
        mid=[x,y,z+.03+(.09*min(1,t-5) if t>=5 else 0)]
        samples.append(dict(t=i*10**8,block=[x,y,z],mid=mid,block_q=[0,0,0,1],pad_q=[1,0,0,0]))
    return samples,events


def test_independent_lift_release_and_rest():
    rows,events=trial()
    assert evaluate(rows,events,SIZE)['lift_m']==pytest.approx(.09)


@pytest.mark.parametrize('failure',['slip','no_lift','wall','follow','missing_event'])
def test_evaluator_rejects(failure):
    rows,events=trial()
    if failure=='slip': rows[35]['mid'][0]+=.025
    if failure=='no_lift': rows[35]['block'][2]=.31
    if failure=='wall': rows[-1]['block'][0]+=.08
    if failure=='follow': rows[55]['block'][2]+=.04
    if failure=='missing_event': events.pop(2)
    with pytest.raises((ValueError,KeyError)): evaluate(rows,events,SIZE)


def test_scene_readback_checks_membership_and_transform():
    from types import SimpleNamespace
    from pick_place import Cycle, PAYLOAD, pose_at
    from moveit_msgs.msg import PlanningScene, AttachedCollisionObject
    from moveit_msgs.msg import CollisionObject
    state=PlanningScene()
    node=SimpleNamespace(size=SIZE,scene=lambda:state,event=lambda *a,**kw:None)
    desired=Cycle.object(node,'grasp_tcp',pose_at([0,0,0],[1,0,0,0]))
    with pytest.raises(RuntimeError): Cycle.check_payload(node,True,desired)
    state.robot_state.attached_collision_objects=[AttachedCollisionObject(link_name='grasp_tcp',object=desired)]
    Cycle.check_payload(node,True,desired)
    state.world.collision_objects=[CollisionObject(id=PAYLOAD)]
    with pytest.raises(RuntimeError): Cycle.check_payload(node,True,desired)
    state.world.collision_objects=[]
    state.robot_state.attached_collision_objects[0].link_name='tool0'
    with pytest.raises(RuntimeError): Cycle.check_payload(node,True,desired)


def test_rejected_plan_never_reaches_execution_client():
    from types import SimpleNamespace
    from pick_place import Cycle
    attempts=[]
    def reject(label,target):
        attempts.append(label)
        raise RuntimeError('fixture collision')
    node=SimpleNamespace(fresh=lambda:[0.]*6,ik=lambda *args:[0.]*6,plan=reject,event=lambda *a,**kw:None)
    with pytest.raises(RuntimeError,match='fixture collision'):
        Cycle.segment(node,'pregrasp',[.72,-.21,.40],.5,True)
    assert attempts==['pregrasp','pregrasp']


def test_clock_rewind_between_perception_callbacks():
    target=StableTarget(SIZE,TASK['pick_bounds'])
    for stamp in range(1_000_000_000,1_800_000_000,200_000_000):
        target.observe(observation(stamp),stamp+100_000_000)
    assert target.get(stamp+150_000_000)
    assert target.get(stamp+120_000_000) is None
    assert target.get(stamp+200_000_000) is None


def test_bilateral_contact_requires_both_pad_pairs_in_one_payload_sample():
    from types import SimpleNamespace
    from ros_gz_interfaces.msg import Contact, Contacts
    from pick_place import Cycle
    state = SimpleNamespace(bilateral_stamp=0)
    msg = Contacts()
    msg.header.stamp.sec = 1
    for side in ('left', 'right'):
        pair = Contact()
        pair.collision1.name = 'block_red::body::block_collision'
        pair.collision2.name = f'ur::{side}_pad::{side}_pad_collision_1'
        msg.contacts.append(pair)
        Cycle.on_contact(state, msg)
        assert state.bilateral_stamp == (0 if side == 'left' else 10**9)


def test_approach_replanning_is_bounded_and_plan_only():
    from types import SimpleNamespace
    from pick_place import Cycle
    from verify_workcell import PlanRejected

    attempts = []

    def reject(label, yaw):
        attempts.append(yaw)
        raise PlanRejected('invalid planning result')

    node = SimpleNamespace(fresh=lambda: [0.] * 6, ik=lambda point, yaw: yaw,
                           plan=reject, event=lambda *args, **kwargs: None)
    with pytest.raises(PlanRejected):
        Cycle.segment(node, 'approach', [.47, -.32, .56], .5, True)
    assert attempts == [.5, .5 + math.pi] * 2


def pair(stamp):
    msg = observation(stamp)
    green = observation(stamp).detections[0]
    green.results[0].hypothesis.class_id = 'green'
    green.bbox.center.position.y = -.35
    msg.detections.append(green)
    return msg


@pytest.mark.parametrize('bad', ['duplicate', 'missing', 'stale', 'clutter', 'gap', 'repeat', 'yaw'])
def test_sort_requires_complete_stable_scene(bad):
    from pick_geometry import StableScene
    scene = StableScene(['red', 'green'], SIZE, [.69,1.05,-.45,-.13], 0)
    for stamp in range(200_000_000, 1_000_000_000, 200_000_000):
        scene.observe(pair(stamp), stamp)
    assert scene.get(stamp)[1]['green'][1] == -.35
    msg = pair(stamp + 200_000_000)
    now = stamp + 200_000_000
    if bad == 'duplicate': msg.detections[1].results[0].hypothesis.class_id = 'red'
    if bad == 'missing': msg.detections.pop()
    if bad == 'stale': now += 800_000_000
    if bad == 'clutter': msg.detections[1].bbox.center.position.y = -.22
    if bad == 'gap': msg = pair(now + 200_000_000); now += 200_000_000
    if bad == 'repeat': msg = pair(stamp)
    if bad == 'yaw': msg.detections[1].bbox.center.orientation = observation(now,1.).detections[0].bbox.center.orientation
    scene.observe(msg, now)
    assert scene.get(now) is None


def test_second_pick_excludes_observations_before_clearance():
    from pick_geometry import StableScene
    scene = StableScene(['green'], SIZE, [.69,1.05,-.45,-.13], 10**9)
    for stamp in range(10**9, 2*10**9, 200_000_000):
        msg = pair(stamp)
        msg.detections.pop(0)
        scene.observe(msg, stamp)
        assert bool(scene.get(stamp)) == (stamp == 1_800_000_000)


def test_mixed_contact_cannot_authorize_grasp():
    from types import SimpleNamespace
    from ros_gz_interfaces.msg import Contact, Contacts
    from pick_place import Cycle
    state = SimpleNamespace(color='green', bilateral_stamp=0)
    msg = Contacts()
    msg.header.stamp.sec = 1
    for side,color in [('left','red'), ('right','green')]:
        contact = Contact()
        contact.collision1.name = f'block_{color}::body::block_collision'
        contact.collision2.name = f'ur::{side}_pad::collision'
        msg.contacts.append(contact)
    Cycle.on_contact(state,msg,'green')
    assert state.bilateral_stamp == 0
    msg.contacts[0].collision1.name = msg.contacts[1].collision1.name
    Cycle.on_contact(state,msg,'red')
    assert state.bilateral_stamp == 0
    Cycle.on_contact(state,msg,'green')
    assert state.bilateral_stamp == 10**9


def test_sort_occupancy_survives_attachment():
    from types import SimpleNamespace
    from pick_place import Cycle, pose_at
    from moveit_msgs.msg import PlanningScene, AttachedCollisionObject
    scene = PlanningScene()
    node = SimpleNamespace(size=SIZE, scene=lambda: scene, event=lambda *a,**kw: None)
    green = Cycle.object(node,'world',pose_at([.71,-.3,.31],[0,0,0,1]))
    green.id = 'green_payload'
    red = Cycle.object(node,'grasp_tcp',pose_at([0,0,0],[1,0,0,0]))
    scene.robot_state.attached_collision_objects=[AttachedCollisionObject(link_name='grasp_tcp',object=red)]
    scene.world.collision_objects=[green]
    node.occupancy={'green':green}
    node.check_payload=lambda *args: Cycle.check_payload(node,*args)
    Cycle.verify_occupancy(node)
    scene.world.collision_objects=[]
    with pytest.raises(RuntimeError): Cycle.verify_occupancy(node)


def test_wrong_bin_and_late_displacement_fail():
    from manipulation_scene import BINS
    rows,events=trial()
    with pytest.raises(ValueError,match='tray'):
        evaluate(rows,events,SIZE,BINS['green'])
    rows[-1]['block'][:2]=BINS['green']
    with pytest.raises(ValueError,match='tray'):
        evaluate(rows,events,SIZE,BINS['red'])


def test_contact_must_be_current_even_if_bridge_precedes_clock():
    from unittest.mock import Mock
    from pick_place import Cycle
    import time
    node = Mock()
    node.bilateral_stamp = 10**9
    node.bilateral_received = time.monotonic()
    now = node.get_clock().now.return_value
    now.nanoseconds = 10**9 - 1
    node.fresh_bilateral = lambda: Cycle.fresh_bilateral(node)

    def tick(condition, timeout, reason):
        assert timeout == .4 and not condition()
        now.nanoseconds += 1
        assert condition()

    node.wait.side_effect = tick
    Cycle.confirm_contact(node, 'carry')
    node.wait.assert_called_once()
    now.nanoseconds += 400_000_000
    assert not node.fresh_bilateral()
    node.wait.side_effect = TimeoutError('stale')
    with pytest.raises(TimeoutError):
        Cycle.confirm_contact(node, 'carry')
