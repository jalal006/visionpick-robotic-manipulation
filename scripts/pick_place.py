"""One observed block, one contact grasp and one fixed destination."""
import argparse
from contextlib import contextmanager
import fcntl
import json
import math
import time

import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, AllowedCollisionEntry
from moveit_msgs.srv import ApplyPlanningScene, GetPositionIK, GetStateValidity, GetPlanningScene
from moveit_msgs.msg import PlanningSceneComponents
from shape_msgs.msg import SolidPrimitive
from vision_msgs.msg import Detection3DArray
from ros_gz_interfaces.msg import Contacts

from workcell_logic import ROOT
from workcell_runtime import GazeboScene, xyz, quaternion
from verify_workcell import PlanRejected, WorkcellVerifier
from verify_jaws import Jaws
from manipulation_scene import TASK, workcell
from pick_geometry import StableTarget, wrist_goal

PADS=['left_pad','right_pad']
PAYLOAD='red_payload'


def pose_at(point,quat):
    pose=Pose()
    pose.position.x,pose.position.y,pose.position.z=map(float,point)
    pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w=map(float,quat)
    return pose


class Cycle(WorkcellVerifier):
    def __init__(self,log):
        super().__init__(workcell(),log)
        self.args.controller='scaled_joint_trajectory_controller'
        self.size=json.loads((ROOT/'config/camera.json').read_text())['block_size']
        self.targets=StableTarget(self.size,TASK['pick_bounds'])
        self.detect=self.create_subscription(Detection3DArray,'/visionpick/localization/detections_3d',
            lambda msg:self.targets.observe(msg,self.get_clock().now().nanoseconds),qos_profile_sensor_data)
        self.jaws=Jaws(self)
        self.executor_client=ActionClient(self,ExecuteTrajectory,'/execute_trajectory')
        self.contact_stamp = 0
        self.bilateral_stamp = 0
        self.bilateral_received = 0.
        self.contact_sub = self.create_subscription(
            Contacts, '/visionpick/payload_contacts', self.on_contact,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.holding=False

    def on_contact(self, msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        self.contact_stamp = stamp
        block = 'block_red::body::block_collision'
        others = set()
        for pair in msg.contacts:
            names = (pair.collision1.name, pair.collision2.name)
            if block in names:
                others.update(names)
        # Gazebo numbers subsequent collision shapes on the same pad link.
        if all(any(name.startswith(f'ur::{pad}::') for name in others) for pad in PADS):
            self.bilateral_stamp = stamp
            self.bilateral_received = time.monotonic()

    def fresh_bilateral(self):
        age = self.get_clock().now().nanoseconds - self.bilateral_stamp
        return (self.bilateral_stamp > 0 and 0 <= age < 400_000_000 and
                time.monotonic() - self.bilateral_received < .4)

    def scene(self):
        req=GetPlanningScene.Request()
        req.components.components=(PlanningSceneComponents.ROBOT_STATE |
            PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS |
            PlanningSceneComponents.WORLD_OBJECT_GEOMETRY | PlanningSceneComponents.ALLOWED_COLLISION_MATRIX)
        return self.service(GetPlanningScene,'/get_planning_scene',req).scene

    def validity(self,q):
        req=GetStateValidity.Request()
        req.robot_state.is_diff=True
        req.robot_state.joint_state.name=self.joints
        req.robot_state.joint_state.position=list(q)
        res=self.service(GetStateValidity,'/check_state_validity',req)
        return dict(valid=res.valid,contacts=[(p.contact_body_1,p.contact_body_2) for p in res.contacts])

    def update(self,world=(),attached=(),acm=None):
        req=ApplyPlanningScene.Request()
        req.scene.is_diff=req.scene.robot_state.is_diff=True
        req.scene.world.collision_objects=list(world)
        req.scene.robot_state.attached_collision_objects=list(attached)
        if acm is not None: req.scene.allowed_collision_matrix=acm
        if not self.service(ApplyPlanningScene,'/apply_planning_scene',req).success:
            raise RuntimeError('MoveIt scene update failed')

    def object(self,frame,pose):
        obj=CollisionObject(id=PAYLOAD)
        obj.header.frame_id=frame
        obj.pose=pose
        obj.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=self.size)]
        obj.primitive_poses=[pose_at([0,0,0],[0,0,0,1])]
        return obj

    def check_payload(self,attached,expected):
        scene=self.scene()
        world=[o for o in scene.world.collision_objects if o.id==PAYLOAD]
        carried=[o for o in scene.robot_state.attached_collision_objects if o.object.id==PAYLOAD]
        if (len(world),len(carried))!=((0,1) if attached else (1,0)):
            raise RuntimeError('Payload readback disagrees with commanded scene transition')
        obj=carried[0].object if attached else world[0]
        if len(obj.primitives)!=1 or not np.allclose(obj.primitives[0].dimensions,self.size):
            raise RuntimeError('Payload size readback failed')
        reference=expected.pose
        if (obj.header.frame_id!=expected.header.frame_id or
                math.dist(xyz(obj.pose.position),xyz(reference.position))>.001 or
                abs(np.dot(quaternion(obj.pose.orientation),quaternion(reference.orientation)))<.9999):
            raise RuntimeError(f'Payload readback mismatch: expected {expected.header.frame_id} {reference}, got {obj.header.frame_id} {obj.pose}')
        self.event('scene_payload',attached=attached,frame=obj.header.frame_id,
                   position=xyz(obj.pose.position),dimensions=list(obj.primitives[0].dimensions))
        if attached and carried[0].link_name!='grasp_tcp':
            raise RuntimeError('Payload attached to wrong link')

    @contextmanager
    def allow_contact(self,links):
        original=self.scene().allowed_collision_matrix
        from copy import deepcopy
        matrix=deepcopy(original)
        for link in [PAYLOAD,*links]:
            if link not in matrix.entry_names:
                matrix.entry_names.append(link)
                for row in matrix.entry_values: row.enabled.append(False)
                matrix.entry_values.append(AllowedCollisionEntry(enabled=[False]*len(matrix.entry_names)))
        i=matrix.entry_names.index(PAYLOAD)
        for link in links:
            j=matrix.entry_names.index(link)
            matrix.entry_values[i].enabled[j]=matrix.entry_values[j].enabled[i]=True
        self.update(acm=matrix)
        try: yield
        finally: self.update(acm=original)

    def ik(self,point,yaw):
        req=GetPositionIK.Request()
        ik=req.ik_request
        ik.group_name=self.args.group
        ik.ik_link_name=self.tip
        ik.robot_state.is_diff=True
        ik.robot_state.joint_state.name=self.joints
        measured=self.fresh()
        seed = measured
        if abs(measured[2]) < .1:
            seed = [-.55, -1.35, 1.15, -1.37, -1.57, 0.]
        ik.robot_state.joint_state.position=seed
        ik.avoid_collisions=True
        ik.timeout.sec=1
        wrist,quat=wrist_goal(point,yaw,self.offset,self.relative)
        ik.pose_stamped=PoseStamped(pose=pose_at(wrist,quat))
        ik.pose_stamped.header.frame_id='base_link'
        res=self.service(GetPositionIK,'/compute_ik',req)
        if res.error_code.val!=1: raise RuntimeError(f'No collision-free IK for {point}: {res.error_code.val}')
        js=res.solution.joint_state
        q=[]
        for j,current in zip(self.joints,measured):
            angle=js.position[js.name.index(j)]
            lo,hi,_=self.limits[j]
            options=[v for v in (angle-2*math.pi,angle,angle+2*math.pi) if lo+.01<v<hi-.01]
            if not options: raise RuntimeError("No equivalent IK within joint limits")
            q.append(min(options,key=lambda v:abs(v-current)))
        return q

    def segment(self,label,point,yaw,alternate=False):
        start_q=self.fresh()
        candidates = [yaw, yaw + math.pi] if alternate else [yaw]
        # OMPL can return an invalid path for both wrist choices from parked.
        # Allow one additional planning round only for an unsuccessful plan.
        if label == 'approach' and alternate:
            candidates *= 2
        for index, candidate in enumerate(candidates):
            try:
                target=self.ik(point,candidate)
                traj=self.plan(label,target)
                endpoint,checks,duration=self.check_trajectory(traj)
                if label in ('lift','descend','place','retreat'):
                    js=traj.joint_trajectory
                    order=[js.joint_names.index(j) for j in self.joints]
                    z0=self.fk(start_q,['grasp_tcp'])[0].pose.position.z
                    for waypoint in js.points:
                        pos=self.fk([waypoint.positions[i] for i in order],['grasp_tcp'])[0].pose.position
                        if (math.hypot(pos.x-point[0],pos.y-point[1])>.009 or
                                not min(z0,point[2])-.004<=pos.z<=max(z0,point[2])+.004):
                            raise RuntimeError('Short tool segment departs vertical corridor')
                break
            except (ValueError,RuntimeError) as exc:
                self.event('candidate_rejected',label=label,yaw=candidate,reason=str(exc))
                if index + 1 == len(candidates):
                    raise
                if index >= 1 and not isinstance(exc, PlanRejected):
                    raise
        start=self.fresh()
        jt=traj.joint_trajectory
        first=jt.points[0].positions
        if any(abs(q-first[jt.joint_names.index(j)])>.005 for j,q in zip(self.joints,start)):
            raise RuntimeError('Arm drifted before execution')
        goal=ExecuteTrajectory.Goal(trajectory=traj,controllers=[self.args.controller])
        self.event('execute_requested',label=label,point=point,yaw=candidate,checks=checks)
        self.gazebo.check_contacts()
        self.monitor_execution=True
        sent=self.executor_client.send_goal_async(goal)
        try:
            self.goal=self.result(sent)
        except BaseException:
            sent.add_done_callback(lambda future: future.result().cancel_goal_async()
                                   if future.result() and future.result().accepted else None)
            raise
        if not self.goal.accepted: raise RuntimeError('Trajectory rejected')
        res=self.result(self.goal.get_result_async(),max(25,4*duration))
        self.goal=None
        self.monitor_execution=False
        if res.status!=4 or res.result.error_code.val!=1: raise RuntimeError('Execution failed')
        deadline=time.monotonic()+6
        first_stamp=None
        while time.monotonic()<deadline:
            q=self.fresh()
            if max(abs(a-b) for a,b in zip(q,endpoint))>.012:
                first_stamp=None
                continue
            if first_stamp is None: first_stamp=self.last_stamp
            if self.last_stamp-first_stamp>=200_000_000: break
        else: raise RuntimeError('Endpoint not settled')
        tcp=self.fk(q,['grasp_tcp'])[0].pose
        desired=Rotation.from_euler('z',candidate)*Rotation.from_euler('x',math.pi)
        orientation_error=(desired.inv()*Rotation.from_quat(quaternion(tcp.orientation))).magnitude()
        if math.dist(xyz(tcp.position),point)>.005 or orientation_error>.035: raise RuntimeError('Measured TCP missed target')
        self.event('settled',label=label,tcp=xyz(tcp.position),joints=q)
        return candidate

    def cycle(self,blocked=False):
        self.prepare()
        self.scene_boxes()
        self.gazebo=GazeboScene(self.config)
        self.gazebo.check_publishers()
        self.targets.frames.clear()
        self.wait(lambda:self.targets.get(self.get_clock().now().nanoseconds) is not None,12,
                  'No stable fresh unique camera target')
        stamp,(x,y,z,yaw)=self.targets.get(self.get_clock().now().nanoseconds)
        self.event('acquired',stamp_ns=stamp,point=[x,y,z],yaw=yaw,destination=TASK['tray_center'])
        if not self.executor_client.wait_for_server(timeout_sec=5): raise RuntimeError('Missing arm executor')
        wrist,tcp=[p.pose for p in self.fk(self.fresh(),[self.tip,'grasp_tcp'])]
        rot=Rotation.from_quat(quaternion(wrist.orientation))
        self.offset=rot.inv().apply(np.array(xyz(tcp.position))-xyz(wrist.position))
        self.relative=rot.inv()*Rotation.from_quat(quaternion(tcp.orientation))
        obj=self.object(self.frame,pose_at([x,y,z],Rotation.from_euler('z',yaw).as_quat()))
        self.update(world=[obj])
        self.check_payload(False,obj)
        if blocked:
            self.event('injected_unreachable',target=[3.,0.,1.])
            self.segment('injected_unreachable',[3.,0.,1.],yaw,True)
            raise RuntimeError('Unexpected unreachable target success')
        self.wait(lambda: self.contact_stamp > 0 and 0 <= self.get_clock().now().nanoseconds - self.contact_stamp < 400_000_000,
                  4, 'No fresh payload contact stream before approach')
        self.event('jaws_open',**self.jaws.command(.024))
        lift=TASK['lift_height']
        yaw=self.segment('approach',[.47,-.32,.56],yaw,True)
        yaw=self.segment('pregrasp',[x,y,z+lift],yaw,True)
        self.segment('descend',[x,y,z],yaw)
        with self.allow_contact(PADS+['visionpick_table']):
            self.bilateral_stamp = 0
            close=self.jaws.command(.004,contact=True)
            self.event('jaws_closed',**close)
            self.wait(self.fresh_bilateral,3,
                      'Missing simultaneous bilateral block contact')
            if not .026<close['opening']<.039: raise RuntimeError('Measured contact aperture outside grasp gate')
            self.holding=True
            self.event('grasp',mode='contact',contact_stamp_ns=self.bilateral_stamp,
                       pad_contact_age_s={p:time.monotonic()-self.bilateral_received for p in PADS},**close)
            att=AttachedCollisionObject(link_name='grasp_tcp',touch_links=PADS)
            att.object=self.object('grasp_tcp',pose_at([0,0,0],[1,0,0,0]))
            self.update(attached=[att])
            self.check_payload(True,att.object)
            self.segment('lift',[x,y,z+lift],yaw)
        # Wait at the settled lift pose for a new bilateral sample before carry.
        lift_stamp = self.get_clock().now().nanoseconds
        self.wait(lambda: self.bilateral_stamp >= lift_stamp and self.fresh_bilateral(),
                  2, 'No fresh bilateral contact at the settled lift pose')
        tx,ty=TASK['tray_center']
        place_z=z+TASK['floor_thickness']+.001
        self.segment('carry',[tx,ty,place_z+lift],yaw)
        with self.allow_contact(PADS+['visionpick_tray_floor']):
            self.segment('place',[tx,ty,place_z],yaw)
            self.event('release',**self.jaws.command(.024))
            self.holding=False
            att.object.operation=CollisionObject.REMOVE
            placed=self.object(self.frame,pose_at([tx,ty,place_z],Rotation.from_euler('z',yaw).as_quat()))
            self.update(world=[placed],attached=[att])
            self.check_payload(False,placed)
        self.segment('retreat',[tx,ty,place_z+lift],yaw)
        self.event('cycle_complete')


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--inject-unreachable',action='store_true')
    parser.add_argument('--log',required=True)
    args=parser.parse_args()
    with (ROOT/'logs/motion.lock').open('w') as lock, open(args.log,'x') as log:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        rclpy.init()
        node=Cycle(log)
        try:
            node.cycle(args.inject_unreachable)
        except Exception as exc:
            node.monitor_execution=False
            if node.goal and node.goal.accepted:
                try: node.result(node.goal.cancel_goal_async(),2)
                except Exception: pass
            node.event('FAIL',reason=str(exc),holding=node.holding)
            return 1
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
    return 0


if __name__=='__main__': raise SystemExit(main())
