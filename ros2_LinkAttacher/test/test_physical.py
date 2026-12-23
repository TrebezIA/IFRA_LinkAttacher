"""Physical mode of the gz-sim plugin, against a headless Gazebo.

Run by hand, with ROS and the workspace sourced: python3 test/test_physical.py
"""
import os
import re
import signal
import subprocess  # nosec B404
import sys
import time
from typing import Any, Dict

import rclpy
from rclpy.node import Node

from linkattacher_msgs.srv import AttachLink, DetachLink

WORLD = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'physical.world')


def heights() -> Dict[str, float]:
    """Return the world z of every top-level model."""
    text = subprocess.run(['gz', 'topic', '-e', '-n', '1', '-t', '/world/physical/pose/info'],
                          capture_output=True, text=True, timeout=10, check=True).stdout  # nosec B603 B607
    found = {}
    for block in re.split(r'^pose \{', text, flags=re.MULTILINE)[1:]:
        name = re.search(r'^  name: "([^"]*)"', block, re.MULTILINE).group(1)
        position = re.search(r'^  position \{(.*?)^  \}', block, re.MULTILINE | re.DOTALL)
        z = re.search(r'z: (\S+)', position.group(1)) if position else None
        found.setdefault(name, float(z.group(1)) if z else 0.0)
    return found


def call(node: Node, kind: Any, service: str, box: str, link: str = 'wrist') -> Any:
    client = node.create_client(kind, service)
    assert client.wait_for_service(20.0), service  # nosec B101
    request = kind.Request(model1_name='robot', link1_name=link, model2_name=box, link2_name='link')
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
    return future.result()


def remove(name: str) -> None:
    request = f'name: "{name}" type: 2'
    subprocess.run(  # nosec B603 B607
        ['gz', 'service', '-s', '/world/physical/remove', '--reqtype', 'gz.msgs.Entity', '--reptype',
         'gz.msgs.Boolean', '--timeout', '3000', '--req', request], check=True)


def near(value: float, expected: float, tolerance: float = 0.001) -> None:
    assert abs(value - expected) < tolerance, f'{value} is not {expected} +- {tolerance}'  # nosec B101


def check(node: Node) -> None:
    assert call(node, AttachLink, 'ATTACHLINK', 'missing').success is False  # nosec B101
    time.sleep(1.5)
    now = heights()
    near(now['box_a'], 0.15)
    near(now['box_b'], 0.15, 0.02)  # a free box_* falls (no pose lock); a hard landing sinks in a little
    empty = now['cup']
    assert call(node, AttachLink, 'ATTACHLINK', 'box_a').success  # nosec B101
    assert call(node, AttachLink, 'ATTACHLINK', 'box_a').success is False  # nosec B101
    assert call(node, DetachLink, 'DETACHLINK', 'box_b').success is False  # nosec B101
    # Take the ground away from under the box: only the joint to the cup holds it now.
    remove('ground')
    time.sleep(1.5)
    now = heights()
    near(empty - now['cup'], 4.5 * 9.8 / 5000)
    near(0.15 - now['box_a'], 4.5 * 9.8 / 5000)
    assert now['box_b'] < -1.0  # nosec B101
    assert call(node, DetachLink, 'DETACHLINK', 'box_a').success  # nosec B101
    time.sleep(1.0)
    now = heights()
    near(now['cup'], empty)
    assert now['box_a'] < -1.0  # nosec B101
    # Removing a held box does not kill the server, but its mass stays on the joint: DART has moved the body into the
    # holder's model. Detach a box before removing it.
    assert call(node, AttachLink, 'ATTACHLINK', 'box_a').success  # nosec B101
    remove('box_a')
    time.sleep(1.0)
    assert 'box_a' not in heights()  # nosec B101


def main() -> None:
    server = subprocess.Popen(['gz', 'sim', '-s', '-r', '-v', '2', WORLD], start_new_session=True)  # nosec B603 B607
    rclpy.init()
    node = rclpy.create_node('test_physical')
    try:
        check(node)
        assert server.poll() is None, 'the server died'  # nosec B101
    finally:
        os.killpg(server.pid, signal.SIGKILL)
        rclpy.try_shutdown()
    print('test_physical: passed')


if __name__ == '__main__':
    sys.exit(main())
