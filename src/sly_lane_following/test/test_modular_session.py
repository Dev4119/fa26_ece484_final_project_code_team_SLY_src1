"""GEM07 supervisor regression checks; run in an isolated ROS domain."""
import json
from pathlib import Path
import sys
from threading import Condition
import time
from types import SimpleNamespace

import pytest

pytest.importorskip('pacmod2_msgs.msg')
import rclpy
from sensor_msgs.msg import Image
from std_msgs.msg import Header, String


@pytest.fixture
def module(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[3] / 'scripts'))
    import e4_session
    return e4_session


def test_cli_default_and_legacy_selection(module, monkeypatch):
    monkeypatch.delenv('SLY_VISION_DEVICE', raising=False)
    for flags, permit, sign in [(['--stack'], 'operator', False),
                                (['--stack', '--stop-sign'], 'operator', True),
                                (['--stack', '--permit', 'terminal'], 'terminal', False),
                                ([], 'joy', False)]:
        monkeypatch.setattr(sys, 'argv', ['e4_session.py', *flags])
        args = module.parse_args()
        assert (args.permit, args.stop_sign) == (permit, sign)


def test_optional_inputs_and_child_exits_leave_supervisor_alive(tmp_path, monkeypatch, module):
    monkeypatch.setenv('SLY_STOP_WEIGHTS', str(tmp_path / 'missing_stop.pt'))
    monkeypatch.setenv('SLY_ROAD_USER_WEIGHTS', str(tmp_path / 'missing_road.pt'))
    rclpy.init()
    node = module.Session(tmp_path, separate=True, modular=True, observe=True,
                          permit='operator', diagnostics=False)
    try:
        # Dry-run the normal launch plan; no actuator nodes or drivers are created.
        launched = {}
        monkeypatch.setattr(node, 'launch', lambda name, command: launched.update({name: command}))
        node.start()
        assert {'pursuit','centerline','adapter'} <= launched.keys()
        assert 'objects' not in launched
        assert 'modular_stack:=true' in launched['adapter']
        node.processes['objects'] = SimpleNamespace(poll=lambda: 1, returncode=1)
        seen = []
        node.create_subscription(Header, '/sly/session/alive', lambda msg: seen.append(msg.frame_id), 2)
        deadline = time.monotonic() + 2.
        node.create_timer(.05, lambda: setattr(node, 'request_stop', time.monotonic() >= deadline))
        node.on_startup_event(String(data='{"step":"PACMOD_ENABLED"}'))
        node.monitor()
        assert 'GEM07' in seen
        events = [json.loads(line) for line in (tmp_path/'events.jsonl').read_text().splitlines()]
        assert any(x['event']=='MODULE_UNAVAILABLE' and x['detail']['module']=='objects' for x in events)
        assert sum(x['event']=='MODULE_EXIT' for x in events)==1
        assert any(x['event']=='STARTUP_EVENT' and x['detail']['step']=='PACMOD_ENABLED' for x in events)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_unequipped_e4_camera_still_submits_rgb_detection():
    from sly_lane_following.m4_objects import ObjectObserver
    msg = Image()
    msg.header.stamp.sec = 1
    state = SimpleNamespace(infos=[], platform='e4', clouds=[], busy=Condition(), pending=None,
                            pending_replacements=0, camera_info_misses=0, last_image_ns=None,
                            get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1_000_000_000)))
    ObjectObserver.on_image(state, msg)
    assert state.pending[:3] == (msg, None, None)
    assert state.camera_info_misses == 1
