"""Raw optical pixels to a known horizontal plane in robot base coordinates."""
import math
import cv2
import numpy as np

OPTICAL = 'overhead_rgb_optical'


def intrinsics(info, resolution):
    k = np.asarray(info.k, dtype=float).reshape(3, 3)
    d = np.asarray(info.d, dtype=float)
    roi = info.roi
    if ((info.width, info.height) != tuple(resolution) or
        info.binning_x not in (0, 1) or info.binning_y not in (0, 1) or
        any((roi.width, roi.height, roi.x_offset, roi.y_offset, roi.do_rectify)) or
        info.distortion_model != 'plumb_bob' or len(d) not in (4, 5) or
        not np.isfinite(k).all() or not np.isfinite(d).all() or
        min(k[0,0], k[1,1]) <= 0 or not np.allclose(k[2], [0,0,1]) or
        k[0,1] != 0 or k[1,0] != 0):
        raise ValueError('Unsupported raw camera calibration')
    return k, d


def intersect(pixels, k, d, rotation, origin, height):
    uv = cv2.undistortPoints(np.asarray(pixels, dtype=float).reshape(-1,1,2), k, d).reshape(-1,2)
    rays = np.column_stack((uv, np.ones(len(uv)))) @ rotation.T
    if np.any(abs(rays[:,2]) < 1e-9):
        raise ValueError('Ray parallel to surface')
    distance = (height - origin[2]) / rays[:,2]
    points = origin + distance[:,None] * rays
    if not np.isfinite(points).all() or np.any(distance <= 0):
        raise ValueError('Invalid or backward ray')
    return points


def estimate(box, calibration, rotation, origin, table, size, resolution):
    x,y,w,h,theta = box
    if not all(map(math.isfinite, box)) or h <= 0 or w <= h:
        raise ValueError('Invalid long-axis box')
    center = np.array([x,y])
    axis = np.array([math.cos(theta), math.sin(theta)])
    half = w/2 * axis
    side = h/2 * np.array([-axis[1],axis[0]])
    corners = np.array([center+i*half+j*side for i in (-1,1) for j in (-1,1)])
    if np.any(corners < 0) or np.any(corners >= resolution):
        raise ValueError('Clipped box')
    tx,ty,tz = table['pose'][:3]
    dx,dy,dz = table['dimensions']
    top = tz + dz/2 + size[2]
    point, a, b = intersect([center, center-half, center+half], *calibration, rotation, origin, top)
    if np.any(np.abs(np.array([point, a, b])[:, :2] - [tx, ty]) > np.array([dx, dy])/2):
        raise ValueError('Outside table')
    yaw = math.atan2(b[1]-a[1], b[0]-a[0]) % math.pi
    return float(point[0]), float(point[1]), top-size[2]/2, yaw
