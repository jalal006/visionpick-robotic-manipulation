import json
import math
from pathlib import Path
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as qos
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray, Detection2D, ObjectHypothesisWithPose
from block_detector import detect


class Detector(Node):
    def __init__(self):
        super().__init__('visionpick_block_detector')
        self.config=json.loads((Path(__file__).resolve().parents[1]/'config/detector.json').read_text())
        self.bridge=CvBridge()
        self.detections=self.create_publisher(Detection2DArray,'/visionpick/detections',qos)
        self.overlay=self.create_publisher(Image,'/visionpick/camera/overlay',qos)
        self.create_subscription(Image,'/visionpick/camera/image_raw',self.process,qos)

    def process(self,msg):
        try:
            image=self.bridge.imgmsg_to_cv2(msg,'bgr8').copy()
        except Exception as exc:
            self.get_logger().error(str(exc))
            return
        result=Detection2DArray(header=msg.header)
        for color,x,y,w,h,angle in detect(image,self.config):
            d=Detection2D(header=msg.header)
            d.bbox.center.position.x,d.bbox.center.position.y=x,y
            d.bbox.center.theta=angle
            d.bbox.size_x,d.bbox.size_y=w,h
            hit=ObjectHypothesisWithPose()
            hit.hypothesis.class_id=color
            hit.hypothesis.score=1.
            d.results=[hit]
            result.detections.append(d)
            corners=cv2.boxPoints(((x,y),(w,h),math.degrees(angle))).astype('int32')
            cv2.polylines(image,[corners],True,(255,255,255),2)
            cv2.putText(image,color,(int(x),int(y)),0,.45,(255,255,255),1)
        overlay=self.bridge.cv2_to_imgmsg(image,'bgr8')
        overlay.header=msg.header
        self.overlay.publish(overlay)
        self.detections.publish(result)


if __name__=='__main__':
    rclpy.init()
    node=Detector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
