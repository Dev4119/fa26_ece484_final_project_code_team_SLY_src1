"""GEM07 camera endpoints may appear after the lane node, or restart with a new QoS."""
from types import SimpleNamespace

import pytest


def test_late_and_restarted_publishers_are_matched_per_topic():
    pytest.importorskip('rclpy')
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sly_lane_following.e4_lane_detection import RecognitionNode

    reliable, best = ReliabilityPolicy.RELIABLE, ReliabilityPolicy.BEST_EFFORT
    offers = dict(image=[], info=[])
    removed = []
    fake = SimpleNamespace(camera_inputs={}, on_image=None, on_info=None,
        get_parameter=lambda k: SimpleNamespace(value='image' if k == 'image_topic' else 'info'),
        get_publishers_info_by_topic=lambda t: [SimpleNamespace(qos_profile=QoSProfile(depth=2, reliability=x)) for x in offers[t]],
        destroy_subscription=removed.append, create_subscription=lambda *args: object(),
        get_logger=lambda: SimpleNamespace(info=lambda message: None))
    def refresh():
        RecognitionNode.refresh_camera_qos(fake, QoSProfile(depth=2, reliability=best))
        return {topic: entry[0] for topic, entry in fake.camera_inputs.items()}

    assert refresh() == {'image': best, 'info': best}
    offers.update(image=[reliable], info=[best])
    assert refresh() == {'image': reliable, 'info': best}
    first = fake.camera_inputs.copy()
    assert refresh()['image'] == reliable and fake.camera_inputs == first
    offers['image'] = []
    assert refresh()['image'] == reliable and fake.camera_inputs == first
    offers['image'] = [reliable, best]
    offers['info'] = [reliable]
    assert refresh() == {'image': best, 'info': reliable}
    assert len(removed) == 3


def test_info_wait_after_pause_does_not_invalidate_a_newer_pair():
    pytest.importorskip('rclpy')
    from sensor_msgs.msg import CameraInfo, Image
    from sly_lane_following.node import LaneNode, stamp_ns

    now = 2_000_000_000
    failures, processed = [], []
    node = SimpleNamespace(
        check_clock=lambda: now, timeout=.5, last_received=0, last_source=None,
        last_processed=None, pair_wakeup=None, images={}, infos={}, cache=LaneNode.cache,
        waiting_for_info=None, timeout_sent=False, last_header=None, last_decoded=None,
        failure=lambda reason, header: failures.append((reason, stamp_ns(header))),
        bridge=SimpleNamespace(imgmsg_to_cv2=lambda *args, **kwargs: None),
        process_camera_frame=lambda raw, info, stamp, header: processed.append(stamp))

    first = Image()
    first.header.stamp.sec = 2
    LaneNode.on_image(node, first)
    LaneNode.tick(node)
    assert failures == [] and processed == []

    now += 210_000_000
    second = Image()
    second.header.stamp.sec, second.header.stamp.nanosec = divmod(now, 10**9)
    LaneNode.on_image(node, second)
    LaneNode.tick(node)
    assert failures == [('CAMERA_INFO_MISSING', stamp_ns(first.header))]
    assert processed == []

    now += 10_000_000
    LaneNode.on_info(node, CameraInfo(header=second.header))
    LaneNode.tick(node)
    assert processed == [stamp_ns(second.header)]
    assert node.waiting_for_info is None
