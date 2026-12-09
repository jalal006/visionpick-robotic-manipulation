"""Plan to synthetic TCP targets from the parked arm in an empty M5 workcell."""
import fcntl
import json
import math
import tempfile
from pathlib import Path

import numpy as np
import rclpy
from scipy.spatial.transform import Rotation

from manipulation_scene import TASK
from pick_place import Cycle
from workcell_logic import ROOT
from workcell_runtime import quaternion, xyz


def probe(node):
    node.prepare()
    node.scene_boxes()
    parked = node.fresh()
    wrist, tcp = [p.pose for p in node.fk(parked, [node.tip, 'grasp_tcp'])]
    wrist_rotation = Rotation.from_quat(quaternion(wrist.orientation))
    node.offset = wrist_rotation.inv().apply(np.subtract(xyz(tcp.position), xyz(wrist.position)))
    node.relative = wrist_rotation.inv() * Rotation.from_quat(quaternion(tcp.orientation))
    x0, x1, y0, y1 = TASK['pick_bounds']
    tx, ty = TASK['tray_center']
    points = [
        ('near_corner_pregrasp', [x0, y1, .40], 50),
        ('far_corner_pregrasp', [x1, y0, .40], 135),
        ('pickup_height', [(x0+x1)/2, (y0+y1)/2, .31], 50),
        ('tray_clearance', [tx, ty, .407], 50),
        ('tray_release', [tx, ty, .317], 50),
        ('camera_outer_corner', [1.05, -.45, .40], 50),
    ]
    rows = []
    for label, point, degrees in points:
        for yaw in (degrees, degrees+180):
            row = dict(label=label, tcp_m=point, yaw_deg=yaw)
            try:
                target = node.ik(point, math.radians(yaw))
                trajectory = node.plan(label, target)
                _, checks, _ = node.check_trajectory(trajectory)
                row.update(accepted=True, checked_states=checks)
            except RuntimeError as error:
                reason = str(error)
                if not reason.startswith(('No collision-free IK', 'No equivalent IK',
                                          'Expected a valid plan', 'Planned path is in collision')):
                    raise
                row.update(accepted=False, reason=reason)
            rows.append(row)
    if max(abs(a-b) for a,b in zip(parked, node.fresh())) > .005:
        raise RuntimeError('Arm moved during plan-only probes')
    return rows


def main():
    directory = Path(tempfile.mkdtemp(prefix='reachability-', dir=ROOT/'logs'))
    print(f'Run directory: {directory}', flush=True)
    with (ROOT/'logs/motion.lock').open('a') as lock, (directory/'plans.jsonl').open('x') as log:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        rclpy.init()
        node = Cycle(log)
        try:
            rows = probe(node)
            (directory/'result.json').write_text(json.dumps(rows, indent=2)+'\n')
            for row in rows:
                print(json.dumps(row))
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
