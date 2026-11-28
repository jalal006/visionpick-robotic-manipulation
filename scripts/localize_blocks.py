"""Exact-stamp, bounded-latency localization. This node only publishes observations."""
import json
import math
import time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data as qos
from sensor_msgs.msg import CameraInfo
from vision_msgs.msg import Detection2DArray, Detection3DArray, Detection3D
from tf2_ros import Buffer, TransformListener, TransformException
from localization_geometry import OPTICAL, estimate, intrinsics

ROOT = Path(__file__).resolve().parents[1]


class Matches:
    def __init__(self):
        self.rows = {}
        self.last = self.clock = 0

    def tick(self, now, wall):
        if now < self.clock:
            self.rows.clear()
            self.last = 0
        self.clock = now
        expired = False
        for stamp, (born, _) in list(self.rows.items()):
            if wall-born > 1 or stamp <= self.last or now-stamp > 1_000_000_000:
                expired |= stamp > self.last
                del self.rows[stamp]
        return expired

    def add(self, key, msg, now, wall):
        expired = self.tick(now, wall)
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if msg.header.frame_id != OPTICAL or stamp <= self.last or not now or abs(now-stamp)>1_000_000_000:
            return "Discarding stale stamp or invalid optical header"
        _, row = self.rows.setdefault(stamp, (wall, {}))
        if key in row:
            return "Discarding duplicate sample"
        row[key] = msg
        if len(self.rows)>16:
            del self.rows[min(self.rows)]
            return "Discarding oldest unmatched acquisition"
        if expired:
            return "Expired acquisition without matching inputs or TF"


class Localizer(Node):
    def __init__(self):
        super().__init__('visionpick_localizer')
        config=json.loads((ROOT/'config/camera.json').read_text())
        objects=json.loads((ROOT/'config/workcell.json').read_text())['objects']
        self.table=next(o for o in objects if o['id']=='visionpick_table')
        self.size=config['block_size']
        self.resolution=(config['width'],config['height'])
        self.buffer=Buffer(node=self)
        self.listener=TransformListener(self.buffer,self)
        self.matches=Matches()
        self.pub=self.create_publisher(Detection3DArray,'/visionpick/localization/detections_3d',qos)
        for key,cls,topic in [('boxes',Detection2DArray,'detections'),('info',CameraInfo,'camera/camera_info')]:
            self.create_subscription(cls,'/visionpick/'+topic,lambda m,k=key:self.receive(k,m),qos)
        self.create_timer(.03,self.poll,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def receive(self, key, msg):
        issue = self.matches.add(key, msg, self.get_clock().now().nanoseconds, time.monotonic())
        if issue:
            self.get_logger().warn(issue, throttle_duration_sec=5.)

    def poll(self):
        if self.matches.tick(self.get_clock().now().nanoseconds,time.monotonic()):
            self.get_logger().warn("Expired acquisition without matching inputs or TF", throttle_duration_sec=5.)
        for stamp,(_,row) in sorted(self.matches.rows.items()):
            if stamp > self.matches.clock or row.keys() != {'boxes','info'}: continue
            try:
                tf=self.buffer.lookup_transform('base_link',OPTICAL,Time.from_msg(row['info'].header.stamp)).transform
            except TransformException:
                self.get_logger().warn('Waiting for acquisition-time TF',throttle_duration_sec=5.)
                continue
            self.matches.last=stamp
            try:
                self.pub.publish(self.convert(row['boxes'],row['info'],tf))
            except ValueError as exc:
                self.get_logger().warn(str(exc),throttle_duration_sec=5.)

    def convert(self, boxes, info, tf):
        calibration=intrinsics(info,self.resolution)
        rot=Rotation.from_quat([getattr(tf.rotation,k) for k in 'xyzw']).as_matrix()
        origin=np.array([getattr(tf.translation,k) for k in 'xyz'])
        if not np.isfinite(origin).all():
            raise ValueError('Invalid TF translation')
        result=Detection3DArray()
        result.header.frame_id='base_link'
        result.header.stamp=info.header.stamp
        seen=set()
        for d in boxes.detections:
            if d.header != boxes.header or len(d.results)!=1: raise ValueError('Invalid detection header or hypotheses')
            hit=d.results[0]
            label=hit.hypothesis.class_id
            if label not in ('red','green','blue') or label in seen: raise ValueError('Ambiguous class')
            seen.add(label)
            b=d.bbox
            x,y,z,yaw=estimate((b.center.position.x,b.center.position.y,b.size_x,b.size_y,b.center.theta),
                               calibration,rot,origin,self.table,self.size,self.resolution)
            obj=Detection3D(header=result.header)
            pose=obj.bbox.center
            pose.position.x,pose.position.y,pose.position.z=x,y,z
            pose.orientation.z,pose.orientation.w=math.sin(yaw/2),math.cos(yaw/2)
            obj.bbox.size.x,obj.bbox.size.y,obj.bbox.size.z=self.size
            hit.pose.pose=pose
            obj.results=[hit]
            result.detections.append(obj)
        return result


if __name__=='__main__':
    rclpy.init()
    node=Localizer()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
