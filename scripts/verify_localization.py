"""Evaluate four distinct synchronized acquisitions against a separate scene manifest."""
import cv2
import numpy as np
from cv_bridge import CvBridge
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from rclpy.time import Time
from vision_msgs.msg import Detection3DArray,Detection2DArray
from sensor_msgs.msg import CameraInfo, Image
from localization_geometry import OPTICAL
from workcell_logic import ROOT


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed',type=int,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--timeout',type=float,default=30.)
    parser.add_argument('--empty',action='store_true')
    parser.add_argument('--clipped',choices=['red','green','blue'])
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    manifest=json.loads((ROOT/'logs/camera-layout.json').read_text())
    expected={b['color']:b for b in manifest['blocks'] if b['color']!=args.clipped}
    if manifest['seed']!=args.seed or len(manifest['blocks'])!=(0 if args.empty else 3):
        raise ValueError('Manifest does not describe requested scene')
    rclpy.init()
    node=rclpy.create_node('localization_verifier')
    rows={}
    def take(key,msg):
        stamp=Time.from_msg(msg.header.stamp).nanoseconds
        rows.setdefault(stamp,{})[key]=msg
        if len(rows)>32: del rows[min(rows)]
    for key,cls,topic in [('base',Detection3DArray,'localization/detections_3d'),
            ('image',Detection2DArray,'detections'),('info',CameraInfo,'camera/camera_info')]:
        node.create_subscription(cls,'/visionpick/'+topic,lambda m,k=key:take(k,m),qos)
    if args.clipped:
        detector = json.loads((ROOT / 'config/detector.json').read_text())
        bridge = CvBridge()
        node.create_subscription(Image, '/visionpick/camera/image_raw', lambda m: take('raw', m), qos)
    frames=[]
    report=dict(status='FAIL',seed=args.seed,expected=sorted(expected),frames=frames)
    last=0
    try:
        deadline=time.monotonic()+args.timeout
        while len(frames)<4 and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.1)
            for stamp,row in sorted(rows.items()):
                if stamp<=last or len(row)!=(4 if args.clipped else 3): continue
                last=stamp
                boxes=row['base']
                if boxes.header.frame_id!='base_link' or row['image'].header.frame_id!=OPTICAL or row['info'].header!=row['image'].header:
                    raise ValueError('Invalid synchronized headers')
                counts=Counter(d.results[0].hypothesis.class_id for d in boxes.detections)
                image_labels=[d.results[0].hypothesis.class_id for d in row['image'].detections]
                frame=dict(stamp_ns=stamp,observed=dict(counts),missing=sorted(expected.keys()-counts.keys()),
                    unexpected=sorted(counts.keys()-expected.keys()),duplicates=[k for k,v in counts.items() if v>1],
                    rejected=sorted(set(image_labels)-counts.keys()),errors={})
                if args.clipped:
                    if row['raw'].header != row['info'].header:
                        raise ValueError('Clipping image header mismatch')
                    x0, y0, x1, y1 = detector['roi']
                    image = bridge.imgmsg_to_cv2(row['raw'], 'bgr8')[y0:y1, x0:x1]
                    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
                    mask = np.zeros(hsv.shape[:2], np.uint8)
                    for lo, hi in detector['hues'][args.clipped]:
                        mask |= cv2.inRange(hsv, (lo,detector['s_min'],detector['v_min']), (hi,255,255))
                    edge = np.concatenate([mask[0], mask[-1], mask[1:-1,0], mask[1:-1,-1]])
                    frame['clipped_color'] = args.clipped
                    frame['roi_edge_pixels'] = int(np.count_nonzero(edge))
                    if not frame['roi_edge_pixels']:
                        raise ValueError('Expected color does not touch detector ROI edge')
                frames.append(frame)
                if any(frame[k] for k in ('missing','unexpected','duplicates','rejected')): raise ValueError(str(frame))
                for obj in boxes.detections:
                    if obj.header!=boxes.header: raise ValueError('Invalid object stamp')
                    label=obj.results[0].hypothesis.class_id
                    ref=expected[label]; pose=obj.bbox.center
                    xy=1000*math.hypot(pose.position.x-ref['x'],pose.position.y-ref['y'])
                    yaw=2*math.atan2(pose.orientation.z,pose.orientation.w)
                    angle=abs((math.degrees(yaw-ref['yaw'])+90)%180-90)
                    frame['errors'][label]=dict(xy_mm=xy,yaw_deg=angle)
                    if not (xy<=10 and angle<=10): raise ValueError('Pose tolerance exceeded')
                if len(frames)==4: break
        if len(frames)!=4: raise TimeoutError('No four advancing matched frames by wall deadline')
        report['status']='PASS'
    except Exception as exc:
        report['reason']=str(exc)
    finally:
        (args.output/'result.json').write_text(json.dumps(report,indent=2)+'\n')
        node.destroy_node();rclpy.shutdown()
    print(report['status'],report.get('reason',''))
    return int(report['status']!='PASS')


if __name__=='__main__': raise SystemExit(main())
