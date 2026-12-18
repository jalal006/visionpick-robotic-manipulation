"""Planar pre-pick observation contract. All distances in metres, angles in radians."""
from collections import deque
import math
import numpy as np
from scipy.spatial.transform import Rotation


def yaw_delta(a,b):
    return (a-b+math.pi/2)%math.pi-math.pi/2


class StableTarget:
    def __init__(self,size,bounds,color='red'):
        self.color=color
        self.size=size
        self.bounds=bounds
        self.frames=deque(maxlen=4)
        self.clock=0

    def observe(self,msg,now):
        if now<self.clock: self.frames.clear()
        self.clock=now
        stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        try:
            if not (stamp>0 and 0<=now-stamp<=700_000_000 and msg.header.frame_id=='base_link'
                    and len(msg.detections)==1): raise ValueError
            d=msg.detections[0]
            box=d.bbox
            if (d.header!=msg.header or len(d.results)!=1 or d.results[0].hypothesis.class_id!=self.color
                or not np.allclose([box.size.x,box.size.y,box.size.z],self.size,rtol=0,atol=.0001)): raise ValueError
            q=box.center.orientation
            if not np.allclose(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w,1.,atol=.001) or abs(q.x)+abs(q.y)>.01: raise ValueError
            p=box.center.position
            pose=(p.x,p.y,p.z,2*math.atan2(q.z,q.w)%math.pi)
            xmin,xmax,ymin,ymax=self.bounds
            if not (xmin-.008<=p.x<=xmax+.008 and ymin-.008<=p.y<=ymax+.008 and abs(p.z-.310)<.002): raise ValueError
            if self.frames and stamp<=self.frames[-1][0]: return
            if self.frames and (stamp-self.frames[-1][0]>600_000_000 or
                    any(math.dist(pose[:3],old[:3])>.003 or abs(yaw_delta(pose[3],old[3]))>.04
                        for _,old in self.frames)):
                self.frames.clear()
            self.frames.append((stamp,pose))
        except ValueError:
            self.frames.clear()

    def get(self,now):
        if now < self.clock:
            self.frames.clear()
        self.clock=now
        if len(self.frames)==4 and 0<=now-self.frames[-1][0]<=700_000_000:
            return self.frames[-1]
        return None


def wrist_goal(tcp,yaw,offset,relative_rotation):
    rotation=Rotation.from_euler('z',yaw)*Rotation.from_euler('x',math.pi)
    wrist=rotation*relative_rotation.inv()
    return np.asarray(tcp)-wrist.apply(offset),wrist.as_quat()


class StableScene:
    """Accept four complete frames for exactly the remaining colors."""
    def __init__(self, colors, size, bounds, after):
        self.targets = {c: StableTarget(size, bounds, c) for c in colors}
        self.after = after
        self.clock = after
        self.last = after
        self.clearance = math.hypot(*size[:2]) + .035

    def clear(self):
        for target in self.targets.values():
            target.frames.clear()

    def observe(self, msg, now):
        from vision_msgs.msg import Detection3DArray
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if now < self.clock:
            self.clear()
            raise RuntimeError('Simulation clock rewound during acquisition')
        self.clock = now
        if stamp <= self.last or stamp > now or now - stamp > 700_000_000:
            self.clear()
            return
        if stamp - self.last > 300_000_000:
            self.clear()
        self.last = stamp
        detections = {d.results[0].hypothesis.class_id: d for d in msg.detections
                      if len(d.results) == 1}
        if len(msg.detections) != len(self.targets) or detections.keys() != self.targets.keys():
            self.clear()
            return
        for color, target in self.targets.items():
            target.observe(Detection3DArray(header=msg.header, detections=[detections[color]]), now)
            if not target.frames or target.frames[-1][0] != stamp:
                self.clear()
                return

    def get(self, now):
        rows = {c: target.get(now) for c, target in self.targets.items()}
        if not all(rows.values()):
            return None
        poses = {c: row[1] for c, row in rows.items()}
        if len(poses) == 2 and math.dist(*(p[:2] for p in poses.values())) < self.clearance:
            return None
        return self.last, poses
