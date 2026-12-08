"""Actual ROS node + pyserial over a pseudo-terminal; no mower required.

The peer injects telemetry and inspects drive frames. It does not simulate
physical motion or execute MCU firmware.
"""

import os
import select
import time
from types import SimpleNamespace

import pytest

rclpy = pytest.importorskip("rclpy", reason="ROS 2 required for bridge integration")
from geometry_msgs.msg import Twist
from rclpy.executors import SingleThreadedExecutor
from std_srvs.srv import SetBool

from fastrak_control import driver_node
from fastrak_control.protocol import (
    FLAG_ARM, STATUS_ARMED, STATUS_ESTOP, TYPE_TELEMETRY, Packet, decode, encode,
)


class BridgeRig:
    def __init__(self, node, master, clock):
        self.node = node
        self.master = master
        self.clock = clock
        self.sequence = 0

    def tick(self, telemetry_flags=None):
        if telemetry_flags is not None:
            packet = Packet(TYPE_TELEMETRY, self.sequence, 0, 0, telemetry_flags)
            self.sequence += 1
            os.write(self.master, encode(packet))
            assert select.select([self.node._serial.fileno()], [], [], 1)[0]
        self.node._tick()
        assert select.select([self.master], [], [], 1)[0]
        return decode(os.read(self.master, 14))

    def arm(self, enabled=True):
        return self.node._on_arm(SetBool.Request(data=enabled), SetBool.Response())

    def command(self, linear=0.1, angular=0.0):
        msg = Twist()
        msg.linear.x = linear
        msg.angular.z = angular
        self.node._on_twist(msg)

    def start_motion(self):
        self.tick(0)
        assert self.arm().success
        packet = self.tick(STATUS_ARMED)
        assert (packet.left, packet.right, packet.flags) == (0, 0, FLAG_ARM)
        self.clock.now += 0.8
        self.command()
        return self.tick(STATUS_ARMED)


@pytest.fixture
def bridge(monkeypatch):
    master, slave = os.openpty()
    clock = SimpleNamespace(now=100.0)
    monkeypatch.setattr(driver_node, "time", SimpleNamespace(monotonic=lambda: clock.now))
    rclpy.init(args=["--ros-args", "-p", f"serial_port:={os.ttyname(slave)}"])
    node = None
    try:
        node = driver_node.FasTrakDriver()
        # Most cases use deterministic ticks; the DDS test spins the executor.
        for timer in node.timers:
            timer.cancel()
        rig = BridgeRig(node, master, clock)
        packet = rig.tick()
        assert (packet.left, packet.right, packet.flags) == (0, 0, 0)
        yield rig
    finally:
        if node is not None:
            node._close_serial()
            node.destroy_node()
        rclpy.shutdown()
        os.close(master)
        os.close(slave)


def test_arm_requires_received_telemetry(bridge):
    assert not bridge.arm().success


def test_estop_telemetry_refuses_arm(bridge):
    bridge.tick(STATUS_ESTOP)
    assert not bridge.arm().success
    assert bridge.tick().flags == 0


def test_neutral_handshake_then_motion(bridge):
    packet = bridge.start_motion()
    assert (packet.left, packet.right, packet.flags) == (400, 400, FLAG_ARM)


def test_expired_command_requests_zero(bridge):
    bridge.start_motion()
    bridge.clock.now += 0.3
    packet = bridge.tick(STATUS_ARMED)
    assert (packet.left, packet.right) == (0, 0)


def test_telemetry_loss_disarms(bridge):
    bridge.start_motion()
    bridge.clock.now += 0.6
    bridge.tick()
    assert not bridge.node._arm_requested
    assert not bridge.arm().success
    packet = bridge.tick()
    assert (packet.left, packet.right, packet.flags) == (0, 0, 0)


def test_mcu_disarm_clears_host_arm_request(bridge):
    bridge.start_motion()
    bridge.tick(0)
    packet = bridge.tick()
    assert (packet.left, packet.right, packet.flags) == (0, 0, 0)


def test_reconnect_does_not_preserve_arming(bridge):
    bridge.start_motion()
    bridge.node._close_serial()
    bridge.clock.now += 1.1
    packet = bridge.tick()
    assert (packet.left, packet.right, packet.flags) == (0, 0, 0)


def test_nan_command_cannot_request_motion(bridge):
    bridge.start_motion()
    bridge.command(linear=float("nan"), angular=float("nan"))
    packet = bridge.tick(STATUS_ARMED)
    assert (packet.left, packet.right) == (0, 0)


def test_ros_arm_service_and_velocity_topic_reach_serial(bridge):
    bridge.tick(0)
    operator = rclpy.create_node("fastrak_test_operator")
    executor = SingleThreadedExecutor()
    executor.add_node(bridge.node)
    executor.add_node(operator)
    try:
        client = operator.create_client(SetBool, "fastrak/arm")
        publisher = operator.create_publisher(Twist, "cmd_vel", 10)
        assert client.wait_for_service(timeout_sec=5)
        future = client.call_async(SetBool.Request(data=True))
        executor.spin_until_future_complete(future, timeout_sec=5)
        assert future.done() and future.result().success
        bridge.tick(STATUS_ARMED)
        bridge.clock.now += 0.8

        deadline = time.monotonic() + 5
        while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
        assert publisher.get_subscription_count() > 0
        msg = Twist()
        msg.linear.x = 0.1
        publisher.publish(msg)
        while bridge.node._linear != 0.1 and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
        assert bridge.node._linear == 0.1
        packet = bridge.tick(STATUS_ARMED)
        assert (packet.left, packet.right, packet.flags) == (400, 400, FLAG_ARM)
    finally:
        executor.shutdown()
        operator.destroy_node()
