"""Measure both simulated prismatic joints on the active jaw action."""
import fcntl
import math
from datetime import datetime, timezone
import json
import time
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from workcell_logic import ROOT

JOINTS = ['left_slide', 'right_slide']
ACTION = '/jaw_controller/follow_joint_trajectory'


class Jaws:
    def __init__(self,node):
        self.node=node
        self.sample=None
        self.sub=node.create_subscription(JointState,'/joint_states',self.feedback,qos_profile_sensor_data)
        self.client=ActionClient(node,FollowJointTrajectory,ACTION)

    def feedback(self,msg):
        if all(j in msg.name for j in JOINTS):
            stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            self.sample=(stamp,[msg.position[msg.name.index(j)] for j in JOINTS])

    def command(self,target,contact=False):
        if not 0 <= target <= .030 or not self.client.wait_for_server(timeout_sec=5):
            raise RuntimeError('Invalid jaw target or unavailable simulated controller')
        goal=FollowJointTrajectory.Goal()
        goal.trajectory.joint_names=JOINTS
        goal.trajectory.points=[JointTrajectoryPoint(positions=[target]*2,
                                time_from_start=Duration(sec=1))]
        # Contact can stop the pad before it reaches its unloaded position.
        from control_msgs.msg import JointTolerance
        tol=.009 if contact else .001
        goal.goal_tolerance=[JointTolerance(name=j,position=tol) for j in JOINTS]
        goal.goal_time_tolerance=Duration(sec=2)
        send=self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node,send,timeout_sec=5)
        if not send.done():
            def cancel_late(future):
                handle=future.result()
                if handle and handle.accepted:
                    handle.cancel_goal_async()
            send.add_done_callback(cancel_late)
            raise TimeoutError('Jaw acceptance deadline')
        if not send.result().accepted:
            raise RuntimeError('Jaw goal was not accepted')
        handle=send.result()
        result=handle.get_result_async()
        rclpy.spin_until_future_complete(self.node,result,timeout_sec=12)
        if not result.done():
            rclpy.spin_until_future_complete(self.node,handle.cancel_goal_async(),timeout_sec=2)
            raise TimeoutError('Jaw trajectory deadline')
        if result.result().status!=4 or result.result().result.error_code!=0:
            raise RuntimeError('Jaw controller failed: '+str(result.result().result))
        last=self.sample[0] if self.sample else 0
        deadline=time.monotonic()+3
        while time.monotonic()<deadline:
            rclpy.spin_once(self.node,timeout_sec=.05)
            if self.sample and self.sample[0]>last:
                q=self.sample[1]
                if all(abs(x-target)<=tol for x in q):
                    return dict(command=target,measured=q,opening=.016+sum(q),stamp_ns=self.sample[0])
        raise RuntimeError('Jaw goal lacks fresh measured feedback')


def main():
    from workcell_runtime import WorkcellClient, xyz
    from manipulation_scene import workcell
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument("--sort", action="store_true")
    stamp=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
    with (ROOT/'logs/motion.lock').open('w') as lock, (ROOT/'logs'/f'jaw-check-{stamp}.jsonl').open('x') as log:
        fcntl.flock(lock,fcntl.LOCK_EX | fcntl.LOCK_NB)
        rclpy.init()
        node=WorkcellClient(workcell(parser.parse_args().sort),log)
        try:
            node.args.controller='scaled_joint_trajectory_controller'
            node.prepare()
            node.scene_boxes()
            start=node.fresh()
            flange,tcp=[xyz(p.pose.position) for p in node.fk(start,['flange','grasp_tcp'])]
            if abs(math.dist(flange,tcp)-.116)>.0001: raise RuntimeError('Unexpected tool offset')
            jaws=Jaws(node)
            rows=[jaws.command(q) for q in (.024,.007,.024)]
            if any(rows[0]['measured'][i]-rows[1]['measured'][i]<.015 for i in range(2)):
                raise RuntimeError('Insufficient measured travel')
            if max(abs(a-b) for a,b in zip(start,node.fresh()))>.002:
                raise RuntimeError('Arm drifted during jaw test')
            print(json.dumps(dict(status='PASS',samples=rows,flange_to_tcp_m=math.dist(flange,tcp))))
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__=='__main__': main()
