"""A local, foreground hold-to-run terminal. Only real input events renew permission."""
import os
import sys
import termios
import time
import tty
from select import select

import rclpy
from rclpy.node import Node
from diagnostic_msgs.msg import DiagnosticArray
from std_msgs.msg import Header
from std_srvs.srv import SetBool

TOPIC = '/sly/operator/key_permission'
MAX_KEY_GAP = .25


def supervise():
    if not sys.stdin.isatty() or not sys.stdout.isatty() or os.environ.get('SSH_CONNECTION'):
        raise RuntimeError('请在车载桌面的交互终端运行键盘许可。')
    fd = sys.stdin.fileno()
    settings = termios.tcgetattr(fd)
    node = Node('sly_keyboard_permit')
    pub = node.create_publisher(Header, TOPIC, 1)
    client = node.create_client(SetBool, '/sly/control/enable')
    status = {}
    received = 0.

    def on_status(msg):
        nonlocal received, status
        for row in msg.status:
            if row.name == 'sly/control' and row.hardware_id == 'e4':
                values = {item.key: item.value for item in row.values}
                stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                if 0 <= node.get_clock().now().nanoseconds * 1e-9 - stamp <= .5:
                    status = values
                    received = time.monotonic()

    def pulse(state):
        pub.publish(Header(stamp=node.get_clock().now().to_msg(), frame_id=session+'/'+state))

    node.create_subscription(DiagnosticArray, '/sly/control/status', on_status, 1)
    session = ''
    last_key = 0.
    request = None
    accepted = False
    try:
        deadline = time.monotonic() + 8.
        while not status and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
        session = status.get('keyboard_session', '')
        if not session or status.get('operator_input') != 'keyboard' or status.get('dry_run') != 'False':
            raise RuntimeError('需要先运行 session --permit keyboard，并等待 RECORDING。')
        if status.get('state') == 'STOPPED' or status.get('enabled') != 'False':
            raise RuntimeError('当前会话已结束或已使能。')
        print('保持本终端在前台。长按空格至使能并持续按住；松开即请求停车。Ctrl+C 退出。', flush=True)
        tty.setcbreak(fd)
        termios.tcflush(fd, termios.TCIFLUSH)
        last_spin = time.monotonic()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.02)
            now = time.monotonic()
            if os.tcgetpgrp(fd) != os.getpgrp() or now-last_spin > MAX_KEY_GAP or now-received > .5:
                raise RuntimeError('终端失去前台、控制反馈过期或许可程序超时。')
            last_spin = now
            if status.get('keyboard_session') != session or status.get('state') == 'STOPPED':
                print('会话结束', status.get('reason',''))
                return
            if request and now-last_key > MAX_KEY_GAP:
                print('空格已松开或键盘连发中断，许可已撤销。', flush=True)
                return
            if request and request.done() and not accepted:
                result = request.result()
                print('使能', result.success, result.message, flush=True)
                if not result.success:
                    raise RuntimeError(result.message)
                accepted = True
            if not select([fd], [], [], 0)[0]:
                continue
            # One uninterrupted series of OS key-repeat events. Never renew on a timer,
            # pasted/buffered input, or a single tap followed by silence.
            if os.read(fd, 128) != b' ':
                return
            repeat = now-last_key <= MAX_KEY_GAP
            last_key = now
            if repeat:
                pulse('held')
                if not request and status.get('operator_permission') == 'True' and client.service_is_ready():
                    if any(e.node_name=='rosbag2_recorder' for e in node.get_subscriptions_info_by_topic(TOPIC)):
                        request = client.call_async(SetBool.Request(data=True))
    finally:
        termios.tcsetattr(fd, termios.TCSANOW, settings)
        if session and last_key and rclpy.ok():
            pulse('released')
        node.destroy_node()


if __name__ == '__main__':
    rclpy.init()
    try:
        supervise()
    except KeyboardInterrupt:
        pass
    except RuntimeError as exc:
        sys.exit(str(exc))
    finally:
        rclpy.try_shutdown()
