"""Actual PointCloud2 layout from a miniature scanned floor patch (no simulator truth)."""
import pytest

rclpy = pytest.importorskip("rclpy")
from std_msgs.msg import Header
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32

from sly_lane_following.m4_adapter import clearance_from_scan


def test_positive_floor_coverage_and_obstacle():
    ground = [(8.+i*.05,y,-1.9881) for y in (-.8,-.4,0.,.4,.8) for i in range(5)]
    header = Header(frame_id="velodyne_link")
    assert clearance_from_scan(create_cloud_xyz32(header, ground)) > 5.
    assert .2 < clearance_from_scan(create_cloud_xyz32(header, ground+[(1.8,0.,-1.)])) < .3
    assert clearance_from_scan(create_cloud_xyz32(header, ground[:4])) is None
    # A single observed object 0.8 m away cannot clear four missing sectors.
    assert clearance_from_scan(create_cloud_xyz32(header, [(2.4, 0., -.8)])) is None
    assert clearance_from_scan(create_cloud_xyz32(Header(frame_id='os_lidar'),ground)) is None

def test_ground_occlusion_by_obstacle_gives_bounded_free_space():
    ground = [(8.+i*.05,y,-1.9881) for y in (-.8,.8) for i in range(5)]
    obstacle = [(4.9+i*.005,y,-.8) for y in (-.4,0.,.4) for i in range(5)]
    header = Header(frame_id="velodyne_link")
    assert 3. < clearance_from_scan(create_cloud_xyz32(header,ground+obstacle)) < 3.5


def test_curved_path_ground_support_faces_measured_corridor():
    import math
    import numpy as np
    from sly_lane_following.m4_mission import FRONT, REAR
    from sly_lane_following.m4_path_scan import path_clearance
    from sly_lane_following.stop_range import _MOUNTS

    header = Header(frame_id='velodyne_link')
    mount = _MOUNTS['sim'][2]
    path = [(3.10, -.79), (4.05, -1.46), (5.16, -2.50)]

    def scan(points):
        base = np.asarray(points, float).reshape((-1,3))
        lidar = (base-mount[:3,3]) @ mount[:3,:3]
        return create_cloud_xyz32(header, lidar.astype(np.float32))

    direction = math.atan2(path[-1][1],path[-1][0]-REAR)
    ground = [(r*math.cos(direction+a), r*math.sin(direction+a), -.446)
              for a in (-.10,0.,.10) for r in (8.,8.1,8.2,8.3)]
    audit = {}
    supported, hit = path_clearance(scan(ground),path,'sim',FRONT,REAR,audit)
    assert audit['floor_bins'] == [4,4,4]
    assert supported == pytest.approx(audit['path_horizon_m'])
    assert math.isinf(hit)

    for points in ([],ground[:8],[(x,-y,z) for x,y,z in ground]):
        assert path_clearance(scan(points),path,'sim',FRONT,REAR)[0] is None
    # One inside obstruction remains observable even with no ground evidence.
    near = [(1.55,-.52,-.20)]
    clear, hit = path_clearance(scan(near),path,'sim',FRONT,REAR)
    assert clear is None and 0 < hit < .35
    clear, hit = path_clearance(scan(ground + near),path,'sim',FRONT,REAR)
    assert clear == pytest.approx(hit)
