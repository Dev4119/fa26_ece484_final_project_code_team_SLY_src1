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
