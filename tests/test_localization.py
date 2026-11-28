import math
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from localization_geometry import OPTICAL, estimate, intersect, intrinsics

K = np.array([[750., 0., 320.], [0., 750., 240.], [0., 0., 1.]])
D = np.zeros(5)
DOWN = np.array([[0., -1., 0.], [-1., 0., 0.], [0., 0., -1.]])
ORIGIN = np.array([.87, -.29, .96])
TABLE = dict(pose=[.7, 0., .15], dimensions=[.8, 1.2, .3])
SIZE = [.066, .032, .02]
RES = (640, 480)


@pytest.mark.parametrize('angle', [0., math.pi / 2, math.pi, -.3])
def test_optical_axes_and_block_center(angle):
    box = [395., 165., 70., 30., angle]
    x, y, z, yaw = estimate(box, (K, D), DOWN, ORIGIN, TABLE, SIZE, RES)
    assert (x, y, z) == pytest.approx((.934, -.354, .31))
    expected = math.atan2(-math.cos(angle), -math.sin(angle))
    assert math.sin(yaw - expected) == pytest.approx(0.)


def test_tilted_distorted_image():
    rotation = Rotation.from_euler('y', .2).as_matrix() @ DOWN
    points = np.array([[.9, -.32, .32], [.8, -.35, .32]])
    distortion = np.array([.13, -.015, .001, .002, .0004])
    camera = (points - ORIGIN) @ rotation
    pixels, _ = cv2.projectPoints(camera, np.zeros(3), np.zeros(3), K, distortion)
    assert intersect(pixels, K, distortion, rotation, ORIGIN, .32) == pytest.approx(points, abs=1e-7)


@pytest.mark.parametrize('rotation', [np.eye(3), Rotation.from_euler('y', math.pi / 2).as_matrix()])
def test_backward_parallel(rotation):
    with pytest.raises(ValueError):
        intersect([[320, 240]], K, D, rotation, ORIGIN, .32)


@pytest.mark.parametrize('box,origin', [
    ((0, 0, 50, 25, 0), ORIGIN), ((320, 240, 50, 25, 0), [1.2, 0., .96]),
    ((320, 240, 20, 25, 0), ORIGIN), ((320, 240, 50, 25, math.nan), ORIGIN)])
def test_invalid_box_or_table(box, origin):
    with pytest.raises(ValueError):
        estimate(box, (K, D), DOWN, np.asarray(origin), TABLE, SIZE, RES)


def camera_info():
    return SimpleNamespace(k=K.flatten(), d=D, width=640, height=480, binning_x=0,
        binning_y=1, distortion_model='plumb_bob',
        roi=SimpleNamespace(width=0, height=0, x_offset=0, y_offset=0, do_rectify=False))


@pytest.mark.parametrize('key,value', [('width', 1), ('binning_y', 2), ('distortion_model', 'fisheye'),
    ('k', np.zeros(9)), ('d', [math.nan]*5), ('d', [0]), ('roi', SimpleNamespace(
        width=20, height=0, x_offset=0, y_offset=0, do_rectify=False))])
def test_bad_calibration(key, value):
    info = camera_info()
    setattr(info, key, value)
    with pytest.raises(ValueError):
        intrinsics(info, RES)


def test_exact_stamps_wait_for_tf_and_clock_reset():
    pytest.importorskip('rclpy')
    from geometry_msgs.msg import TransformStamped
    from sensor_msgs.msg import CameraInfo
    from vision_msgs.msg import Detection2DArray, Detection2D, ObjectHypothesisWithPose
    from tf2_ros import Buffer
    from localize_blocks import Localizer, Matches

    stamp = 2_000_000_000
    now = SimpleNamespace(nanoseconds=stamp)
    out = []
    messages = Matches()
    node = SimpleNamespace(buffer=Buffer(), matches=messages, table=TABLE, size=SIZE,
        resolution=RES, get_clock=lambda: SimpleNamespace(now=lambda: now),
        get_logger=lambda: SimpleNamespace(warn=lambda *a, **kw: print(*a)),
        pub=SimpleNamespace(publish=out.append))
    node.convert = lambda *args: Localizer.convert(node, *args)
    info = CameraInfo(width=640, height=480, distortion_model='plumb_bob', k=K.flatten(), d=D)
    info.header.frame_id = OPTICAL
    info.header.stamp.sec = 2
    from copy import deepcopy
    boxes = Detection2DArray(header=deepcopy(info.header))
    obj = Detection2D(header=boxes.header)
    hit = ObjectHypothesisWithPose()
    hit.hypothesis.class_id = 'red'
    obj.results = [hit]
    obj.bbox.center.position.x, obj.bbox.center.position.y = 320., 240.
    obj.bbox.size_x, obj.bbox.size_y = 70., 30.
    boxes.detections = [obj]

    def add(key, msg):
        return messages.add(key, msg, now.nanoseconds, time.monotonic())

    assert add('boxes', boxes) is None
    assert add('boxes', boxes)
    info.header.stamp.nanosec = 10
    add('info', deepcopy(info))
    Localizer.poll(node)
    assert not out
    info.header.stamp.nanosec = 0
    add('info', info)
    Localizer.poll(node)
    assert not out

    transform = TransformStamped(child_frame_id=OPTICAL)
    transform.header.frame_id = 'base_link'
    transform.transform.rotation.x, transform.transform.rotation.y = (math.sqrt(.5), -math.sqrt(.5))
    transform.transform.rotation.w = 0.
    transform.transform.translation.z = .96
    for sec, x in [(2, .8), (3, 1.)]:
        transform.header.stamp.sec = sec
        transform.transform.translation.x = x
        node.buffer.set_transform(transform, 'fixture')
    Localizer.poll(node)
    assert len(out) == 1
    assert out[0].header.frame_id == 'base_link'
    assert out[0].header.stamp == info.header.stamp
    assert out[0].detections[0].bbox.center.position.x == pytest.approx(.8)
    assert add('info', info)
    Localizer.poll(node)
    assert len(out) == 1
    boxes.detections.append(obj)
    with pytest.raises(ValueError, match='Ambiguous'):
        node.convert(boxes, info, transform.transform)
    boxes.detections.clear()
    assert not node.convert(boxes, info, transform.transform).detections

    now.nanoseconds = 500_000_000
    messages.tick(now.nanoseconds, time.monotonic())
    assert not messages.rows and messages.last == 0
    assert add('info', info)  # too far in the future
    info.header.stamp.sec = 0
    assert add('info', info)  # zero
    info.header.stamp.nanosec = now.nanoseconds
    info.header.frame_id = 'wrong'
    assert add('info', info)
    info.header.frame_id = OPTICAL
    for i in range(20):
        info.header.stamp.nanosec += 1
        add('info', info)
    assert len(messages.rows) == 16
    messages.tick(now.nanoseconds, time.monotonic()+2)
    assert not messages.rows
