"""Regression for the source-stamped interfaces, independent of GPU and PACMod."""
import json
import os
import time
from pathlib import Path

import cv2
import numpy as np
import pytest
import yaml

from sly_lane_following.core import LaneDetector
from sly_lane_following.geometry import GroundProjector, VisualPurePursuit, load_control_config
from sly_lane_following.lane_frame import GROUND_FRAME, PathFollower, current_paint_spans, path_frame

CONFIG = Path(__file__).parents[1]/'config'
GEOMETRY = load_control_config(CONFIG/'e4_pure_pursuit.yaml')
CAM = dict(width=768, height=480, K=[500., 0., 384., 0., 500., 240., 0., 0., 1.],
           D=[0.]*5, distortion_model='plumb_bob')


def striped_image():
    rgb = np.full((480, 768, 3), 75, np.uint8)
    forward = np.linspace(4., 20., 80)
    for y in (-1.6, 1.6):
        pts = np.c_[forward, np.full(len(forward), y)]
        pixels = GroundProjector(GEOMETRY).image(pts, CAM)
        cv2.polylines(rgb, [np.rint(pixels).astype(np.int32)], False, (255,255,255), 5)
    return rgb


def test_split_mask_and_path_match_legacy_on_same_exposures():
    config = dict(yaml.safe_load((CONFIG/'real_enet.yaml').read_text()), mask_backend='opencv')
    detector, recognizer, identities = (LaneDetector(config) for _ in range(3))
    original, center = (VisualPurePursuit(GEOMETRY) for _ in range(2))
    follower = PathFollower(GEOMETRY)
    rgb = striped_image()
    positives = 0
    for i in range(15):
        stamp = 3_000_000_000 + i*100_000_000
        result = detector.process(rgb, CAM, stamp)
        legacy = original.compute(result, rgb.shape, stamp, CAM)
        recognizer.configure_image(rgb, CAM)
        rectified, mask = recognizer.segment(rgb)
        split = identities.process(rectified, CAM, stamp, observed_mask=mask)
        assert split['selected'] == result['selected']
        split['control'] = center.compute(split, rgb.shape, stamp, CAM, path_only=True)
        frame = path_frame(stamp, 'oak', split, 'test:0')
        actual = follower.follow(json.loads(json.dumps(frame, allow_nan=False)), stamp)
        assert actual['valid'] == legacy['valid']
        assert actual['speed'] == pytest.approx(legacy['speed'])
        assert actual['steering_angle'] == pytest.approx(legacy['steering_angle'])
        np.testing.assert_allclose(actual['path'], legacy['metric_path'])
        positives += actual['valid']
    assert positives > 0


def test_current_paint_support_excludes_gaps_and_cached_paths():
    mask = np.zeros((480, 768), np.uint8)
    rows = np.arange(360, 396, 6)
    mask[rows, 320] = 255
    mask[rows[2], 320] = 0
    points = np.c_[np.full(len(rows), 320), rows]
    spans = current_paint_spans([{'id': 8, 'knots': points}], {8:'right'},
                                GroundProjector(GEOMETRY), CAM, mask, 6)
    assert len(spans['right']) == 2
    assert spans['right'][0][0] > spans['right'][1][1]
    result = dict(reason='OK', observed_paint_x_m=spans,
                  control=dict(metric_valid=True, metric_path=[[4., .2], [6., .1]],
                               observation_mode='single_right', reliable_forward_end_m=6.))
    frame = path_frame(123, 'oak', result, '1')
    assert frame['path_extent_x_m'] == [4., 6.] and frame['observed_paint_x_m'] == spans
    result['control']['observation_mode'] = 'predicted_cached_path'
    cached = path_frame(124, 'oak', result, '1')
    assert cached['source'] == 'cached' and cached['observed_paint_x_m'] == {}
    assert cached['reliable_forward_end_m'] is None


def test_replay_stale_or_wrong_frame_is_never_a_positive_request():
    frame = dict(stamp_ns=1_000_000_000, frame_id=GROUND_FRAME, image_frame='camera',
                 path=[[4., 0.], [6., 0.]], vision='VISION_VALID_PIXELS_ONLY',
                 metric='MODEL_GROUND_PROJECTION', mode='dual', valid=True, epoch='x')
    pp = PathFollower(GEOMETRY)
    assert pp.follow(frame, 1_100_000_000)['speed'] == pytest.approx(.4)
    assert pp.follow(frame, 1_500_000_001)['speed'] == 0.
    assert pp.follow(dict(frame, frame_id='map'), frame['stamp_ns'])['speed'] == 0.
    assert pp.follow(dict(frame, valid=False), frame['stamp_ns'])['speed'] == 0.


@pytest.mark.skipif(os.getenv('ROS_DOMAIN_ID') != '97' or os.getenv('ROS_LOCALHOST_ONLY') != '1',
                    reason='Run in isolated Humble domain 97')
def test_humble_camera_to_auto_request_and_loss(tmp_path):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from cv_bridge import CvBridge
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import String
    from sly_lane_following.e4_lane_detection import RecognitionNode
    from sly_lane_following.e4_centerline import CenterlineNode
    from sly_lane_following.e4_pursuit import PursuitNode

    profile = tmp_path/'lane.yaml'
    profile.write_text(yaml.safe_dump(dict(yaml.safe_load((CONFIG/'real_enet.yaml').read_text()),
                                           mask_backend='opencv')))
    rclpy.init(args=['--ros-args','-p','config:='+str(profile),'-p','process_on_pair:=true'])
    nodes = []
    executor = SingleThreadedExecutor()

    def spin(duration):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=.015)

    try:
        nodes.extend([Node('fixture'), PursuitNode(), CenterlineNode()])
        for node in nodes:
            executor.add_node(node)
        probe = nodes[0]
        output, state = [], []
        probe.create_subscription(String, '/sly/auto/frame', lambda msg:output.append(json.loads(msg.data)), 10)
        probe.create_subscription(String, '/sly/auto/status', lambda msg:state.append(msg.data), 10)
        images = probe.create_publisher(Image, '/oak/rgb/image_raw', 2)
        calibration = probe.create_publisher(CameraInfo, '/oak/rgb/camera_info', 2)
        spin(.65)
        assert 'WAIT_LANE' in state and not any(f['valid'] for f in output)
        detector = RecognitionNode()
        nodes.append(detector)
        executor.add_node(detector)
        info = CameraInfo(width=CAM['width'],height=CAM['height'], k=CAM['K'],
                          d=CAM['D'],distortion_model=CAM['distortion_model'])
        rgb = CvBridge().cv2_to_imgmsg(striped_image(), 'bgr8')
        seen = set()
        for _ in range(32):
            rgb.header.frame_id = 'oak_rgb'
            rgb.header.stamp = probe.get_clock().now().to_msg()
            info.header = rgb.header
            seen.add(rgb.header.stamp.sec*10**9 + rgb.header.stamp.nanosec)
            images.publish(rgb)
            calibration.publish(info)
            spin(.08)
            if any(f['valid'] for f in output):
                break
        assert any(f['valid'] and f['speed']>0 and f['stamp_ns'] in seen for f in output), output[-3:]
        spin(.9)
        assert state[-1] == 'WAIT_LANE'
    finally:
        executor.shutdown()
        for n in reversed(nodes):
            n.destroy_node()
        rclpy.try_shutdown()
