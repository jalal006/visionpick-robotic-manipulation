"""Measure independent magenta component centroids on a calibration-only render."""
import json
import time
from pathlib import Path
import cv2
import numpy as np
from cv_bridge import CvBridge
import rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from rclpy.time import Time
from sensor_msgs.msg import Image,CameraInfo
from tf2_ros import Buffer,TransformListener,TransformException
from scipy.spatial.transform import Rotation
from localization_geometry import OPTICAL,intrinsics

ROOT=Path(__file__).resolve().parents[1]


def main():
    rclpy.init()
    node=rclpy.create_node('landmark_verifier')
    buf=Buffer(); listener=TransformListener(buf,node)
    rows={}
    def take(key,msg):
        stamp=Time.from_msg(msg.header.stamp).nanoseconds
        rows.setdefault(stamp,{})[key]=msg
        if len(rows)>12: del rows[min(rows)]
    for key,cls in [('image_raw',Image),('camera_info',CameraInfo)]:
        node.create_subscription(cls,'/visionpick/camera/'+key,lambda m,k=key:take(k,m),qos)
    end=time.monotonic()+30
    while time.monotonic()<end:
        rclpy.spin_once(node,timeout_sec=.1)
        complete=next((r for r in rows.values() if len(r)==2),None)
        if not complete: continue
        info=complete['camera_info']
        msg=complete['image_raw']
        assert info.header==msg.header and info.header.frame_id==OPTICAL
        at=Time.from_msg(info.header.stamp)
        try:
            transform=buf.lookup_transform(OPTICAL,'world',at).transform
            base=buf.lookup_transform('base_link','world',at).transform
            inertia=buf.lookup_transform('base_link','base_link_inertia',at).transform
        except TransformException: continue
        assert max(abs(getattr(base.translation,k)) for k in 'xyz')<1e-8 and abs(base.rotation.w)>0.999999
        assert abs(inertia.rotation.z)>0.999999
        break
    else: raise TimeoutError('No matched calibration frame and TF')
    image=CvBridge().imgmsg_to_cv2(msg,'bgr8')
    path=ROOT/'logs/m4/calibration';path.mkdir(parents=True,exist_ok=True)
    cv2.imwrite(str(path/'raw.png'),image)
    mask=cv2.inRange(image,(160,0,160),(255,100,255))
    _,_,stats,centers=cv2.connectedComponentsWithStats(mask)
    areas = stats[1:,cv2.CC_STAT_AREA]
    ordered = np.argsort(areas)
    observed = centers[1:][ordered[areas[ordered] > 80]]
    known=json.loads((ROOT/'config/calibration_marks.json').read_text())
    assert len(observed)==len(known)
    rot=Rotation.from_quat([getattr(transform.rotation,k) for k in 'xyzw'])
    t=np.array([getattr(transform.translation,k) for k in 'xyz'])
    k,d=intrinsics(info,(640,480))
    measurements=[]
    for (name,mark), centroid in zip(sorted(known.items(), key=lambda kv: kv[1]["side_m"]), observed):
        point = mark["point"]
        pixel=cv2.projectPoints(np.array([point]),rot.as_rotvec(),t,k,d)[0].reshape(2)
        measurements.append(dict(name=name,world=point,predicted=pixel.tolist(),observed=centroid.tolist(),
                                 error_px=float(np.linalg.norm(centroid-pixel))))
    (path/'result.json').write_text(json.dumps(measurements,indent=2))
    assert max(m['error_px'] for m in measurements)<=3
    print('Calibration PASS')
    node.destroy_node();rclpy.shutdown()


if __name__=='__main__': main()
