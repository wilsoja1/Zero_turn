from __future__ import annotations

import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool

try:
    import serial
except ImportError:  # pragma: no cover
    serial = None

from .mixer import mix_twist
from .protocol import (
    FLAG_ARM,
    STATUS_ARMED,
    STATUS_ESTOP,
    STATUS_WATCHDOG,
    TYPE_DRIVE,
    TYPE_TELEMETRY,
    FrameScanner,
    Packet,
    encode,
)


class FasTrakDriver(Node):
    def __init__(self) -> None:
        super().__init__("fastrak_driver")

        self.declare_parameter("serial_port", "/dev/ttyACM0")
        self.declare_parameter("baud_rate", 115200)
        self.declare_parameter("command_rate_hz", 20.0)
        self.declare_parameter("cmd_timeout_s", 0.25)
        self.declare_parameter("track_width_m", 1.20)
        self.declare_parameter("max_wheel_mps", 0.25)
        self.declare_parameter("max_linear_mps", 0.20)
        self.declare_parameter("max_angular_rps", 0.30)

        self._port_name = str(self.get_parameter("serial_port").value)
        self._baud = int(self.get_parameter("baud_rate").value)
        self._cmd_timeout = float(self.get_parameter("cmd_timeout_s").value)
        self._track = float(self.get_parameter("track_width_m").value)
        self._max_wheel = float(self.get_parameter("max_wheel_mps").value)
        self._max_linear = float(self.get_parameter("max_linear_mps").value)
        self._max_angular = float(self.get_parameter("max_angular_rps").value)

        self._last_twist = Twist()
        self._last_cmd_time = 0.0
        self._arm_requested = False
        self._arming_until = 0.0
        self._seq = 0
        self._serial = None
        self._last_reconnect_attempt = 0.0
        self._scanner = FrameScanner()
        self._mcu_armed = False

        self.create_subscription(Twist, "/cmd_vel", self._on_twist, 10)
        self._status_pub = self.create_publisher(String, "/fastrak/status", 10)
        self.create_service(SetBool, "/fastrak/arm", self._on_arm)

        hz = float(self.get_parameter("command_rate_hz").value)
        self.create_timer(1.0 / hz, self._tick)

        self.get_logger().warning(
            "FasTrak alpha started DISARMED. PTO/blades must remain disabled during drive-by-wire development."
        )

    def _on_twist(self, msg: Twist) -> None:
        msg.linear.x = max(-self._max_linear, min(self._max_linear, msg.linear.x))
        msg.angular.z = max(-self._max_angular, min(self._max_angular, msg.angular.z))
        self._last_twist = msg
        self._last_cmd_time = time.monotonic()

    def _on_arm(self, request: SetBool.Request, response: SetBool.Response):
        if request.data:
            self._arm_requested = True
            self._arming_until = time.monotonic() + 0.75
            self._last_twist = Twist()
            self._last_cmd_time = time.monotonic()
            response.success = True
            response.message = "arm requested; neutral handshake for 0.75 s"
        else:
            self._arm_requested = False
            self._mcu_armed = False
            response.success = True
            response.message = "disarmed"
        return response

    def _ensure_serial(self) -> bool:
        if self._serial and self._serial.is_open:
            return True
        now = time.monotonic()
        if now - self._last_reconnect_attempt < 1.0:
            return False
        self._last_reconnect_attempt = now

        if serial is None:
            self.get_logger().error("pyserial is not installed")
            return False

        try:
            self._serial = serial.Serial(self._port_name, self._baud, timeout=0)
            self._scanner = FrameScanner()
            self._arm_requested = False
            self._mcu_armed = False
            self.get_logger().info(f"opened {self._port_name} at {self._baud}")
            return True
        except Exception as exc:
            self.get_logger().warning(f"serial open failed: {exc}")
            self._serial = None
            return False

    def _close_serial(self) -> None:
        try:
            if self._serial:
                self._serial.close()
        finally:
            self._serial = None
            self._arm_requested = False
            self._mcu_armed = False

    def _tick(self) -> None:
        if not self._ensure_serial():
            return

        now = time.monotonic()
        stale = (now - self._last_cmd_time) > self._cmd_timeout
        moving_allowed = self._arm_requested and now >= self._arming_until and not stale

        if moving_allowed:
            command = mix_twist(
                self._last_twist.linear.x,
                self._last_twist.angular.z,
                self._track,
                self._max_wheel,
            )
            left, right = command.left, command.right
        else:
            left = right = 0

        packet = Packet(
            packet_type=TYPE_DRIVE,
            sequence=self._seq,
            left=left,
            right=right,
            flags=FLAG_ARM if self._arm_requested else 0,
        )
        self._seq = (self._seq + 1) & 0xFFFF

        try:
            self._serial.write(encode(packet))
            waiting = self._serial.in_waiting
            if waiting:
                for rx in self._scanner.feed(self._serial.read(waiting)):
                    if rx.packet_type == TYPE_TELEMETRY:
                        self._handle_telemetry(rx)
        except Exception as exc:
            self.get_logger().error(f"serial I/O failed: {exc}")
            self._close_serial()

    def _handle_telemetry(self, packet: Packet) -> None:
        armed = bool(packet.flags & STATUS_ARMED)
        estop = bool(packet.flags & STATUS_ESTOP)
        watchdog = bool(packet.flags & STATUS_WATCHDOG)

        if self._mcu_armed and not armed:
            self.get_logger().warning("MCU disarmed; host arm request cleared")
            self._arm_requested = False
        self._mcu_armed = armed

        msg = String()
        msg.data = (
            f"armed={armed} estop={estop} watchdog={watchdog} "
            f"left={packet.left} right={packet.right} watchdog_count={packet.aux}"
        )
        self._status_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FasTrakDriver()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
