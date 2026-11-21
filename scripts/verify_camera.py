"""Check four synchronized live camera products and save observed evidence."""
import argparse
from collections import OrderedDict
import json
from pathlib import Path
import time
import math
import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from sensor_msgs.msg import Image, CameraInfo
from vision_msgs.msg import Detection2DArray


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--empty',action='store_true')
    parser.add_argument('--timeout',type=float,default=30.)
    parser.add_argument('--output',type=Path,default=Path('logs/camera-check'))
    args=parser.parse_args()
    args.output.mkdir(exist_ok=True,parents=True)
    rclpy.init()
    node=rclpy.create_node('visionpick_camera_check')
    pending=OrderedDict()
    samples=[]
    def receive(key,msg):
        stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        pending.setdefault(stamp,{})[key]=msg
        while len(pending)>24: pending.popitem(last=False)
    topics={'raw':(Image,'camera/image_raw'),'info':(CameraInfo,'camera/camera_info'),
            'overlay':(Image,'camera/overlay'),'boxes':(Detection2DArray,'detections')}
    for key,(cls,topic) in topics.items():
        node.create_subscription(cls,'/visionpick/'+topic,lambda msg,k=key:receive(k,msg),qos)
    bridge=CvBridge()
    end=time.monotonic()+args.timeout
    result={'status':'FAIL','samples':samples}
    try:
        while time.monotonic()<end and len(samples)<4:
            rclpy.spin_once(node,timeout_sec=.1)
            for stamp,row in list(pending.items()):
                if len(row)!=4: continue
                del pending[stamp]
                if stamp<=0 or samples and stamp<=samples[-1]['stamp_ns']: continue
                info=row['info']
                if not info.header.frame_id or any(m.header.frame_id!=info.header.frame_id for m in row.values()):
                    raise ValueError('Frame IDs disagree')
                for key in ('raw','overlay','info'):
                    if (row[key].width,row[key].height)!=(640,480): raise ValueError('Unexpected dimensions')
                if not (all(math.isfinite(k) for k in info.k) and min(info.k[0],info.k[4])>0):
                    raise ValueError('Invalid intrinsics')
                detections=row['boxes'].detections
                boxes={d.results[0].hypothesis.class_id:[d.bbox.center.position.x,d.bbox.center.position.y,
                       math.degrees(d.bbox.center.theta)] for d in detections}
                for key in ('raw','overlay'):
                    if not cv2.imwrite(str(args.output/(key+'.png')),bridge.imgmsg_to_cv2(row[key],'bgr8')):
                        raise IOError('Cannot save frame')
                samples.append(dict(stamp_ns=stamp,boxes=boxes))
                if sorted(boxes)!=([] if args.empty else ['blue','green','red']) or len(boxes)!=len(detections):
                    raise ValueError(f'Unexpected detections {boxes}')
                result.update(frame=info.header.frame_id,K=list(info.k))
        if len(samples)<4: raise TimeoutError('Timed out waiting for four matched, advancing image stamps')
        result.update(status='PASS',observed_hz=3e9/(samples[-1]['stamp_ns']-samples[0]['stamp_ns']))
    except Exception as exc:
        result['reason']=str(exc)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        (args.output/'result.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result))
    return int(result['status']!='PASS')


if __name__=='__main__':
    raise SystemExit(main())
