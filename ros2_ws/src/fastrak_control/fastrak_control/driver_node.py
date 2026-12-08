from __future__ import annotations

import math
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
from rclpy.node import Node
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

STATUS_PERIOD_S = 0.1


class FasTrakDriver(Node):
    def __init__(self) -> None:
        super().__init__("fastrak_driver")

        self.declare_parameter("serial_port", "/dev/ttyACM0")
        self.declare_parameter("baud_rate", 115200)
        self.declare_parameter("command_rate_hz", 20.0)
        self.declare_parameter("cmd_timeout_s", 0.25)
        self.declare_parameter("telemetry_timeout_s", 0.5)
        self.declare_parameter("serial_write_timeout_s", 0.05)
        self.declare_parameter("track_width_m", 1.20)
        self.declare_parameter("max_wheel_mps", 0.25)
        self.declare_parameter("max_linear_mps", 0.20)
        self.declare_parameter("max_angular_rps", 0.30)

        self._port_name = str(self.get_parameter("serial_port").value)
        self._baud = int(self._positive("baud_rate"))
        self._cmd_timeout = self._positive("cmd_timeout_s")
        self._telemetry_timeout = self._positive("telemetry_timeout_s")
        self._write_timeout = self._positive("serial_write_timeout_s")
        self._track = self._positive("track_width_m")
        self._max_wheel = self._positive("max_wheel_mps")
        self._max_linear = self._positive("max_linear_mps")
        self._max_angular = self._positive("max_angular_rps")
        rate_hz = self._positive("command_rate_hz")

        # A command timeout shorter than the command period would zero every
        # other frame; the firmware watchdog is 250 ms, so the host must be
        # comfortably faster than that.
        if self._cmd_timeout < 2.0 / rate_hz:
            self.get_logger().warning(
                f"cmd_timeout_s={self._cmd_timeout} is less than two command periods "
                f"at {rate_hz} Hz; commands will intermittently be treated as stale"
            )

        self._linear = 0.0
        self._angular = 0.0
        self._last_cmd_time = 0.0
        self._arm_requested = False
        self._arming_until = 0.0
        self._seq = 0
        self._serial = None
        self._last_reconnect_attempt = 0.0
        self._scanner = FrameScanner()
        self._mcu_armed = False
        self._estop = False
        self._watchdog = False
        self._watchdog_count = 0
        self._applied = (0, 0)
        self._last_telemetry_time = 0.0
        self._telemetry_ok = False
        self._last_status_pub = 0.0

        self.create_subscription(Twist, "cmd_vel", self._on_twist, 10)
        self._status_pub = self.create_publisher(DiagnosticArray, "fastrak/status", 10)
        self.create_service(SetBool, "fastrak/arm", self._on_arm)

        self.create_timer(1.0 / rate_hz, self._tick)

        self.get_logger().warning(
            "FasTrak alpha started DISARMED. PTO/blades must remain disabled during drive-by-wire development."
        )

    def _positive(self, name: str) -> float:
        value = float(self.get_parameter(name).value)
        if value <= 0.0:
            raise ValueError(f"parameter {name} must be > 0, got {value}")
        return value

    # ------------------------------------------------------------------ inputs

    def _on_twist(self, msg: Twist) -> None:
        # NaN must be rejected before clamping: max/min compare False against
        # NaN, so max(-m, min(m, nan)) returns +m -- full forward. A non-finite
        # command is treated as an explicit stop rather than ignored, so it
        # cannot leave an earlier motion command in force until the timeout.
        if not (math.isfinite(msg.linear.x) and math.isfinite(msg.angular.z)):
            self.get_logger().error(
                f"non-finite /cmd_vel (linear.x={msg.linear.x}, angular.z={msg.angular.z}); "
                "commanding zero",
                throttle_duration_sec=1.0,
            )
            self._linear = 0.0
            self._angular = 0.0
            self._last_cmd_time = time.monotonic()
            return

        # Clamp into local state rather than mutating the incoming message.
        self._linear = max(-self._max_linear, min(self._max_linear, msg.linear.x))
        self._angular = max(-self._max_angular, min(self._max_angular, msg.angular.z))
        self._last_cmd_time = time.monotonic()

    def _on_arm(self, request: SetBool.Request, response: SetBool.Response):
        if not request.data:
            self._arm_requested = False
            self._mcu_armed = False
            response.success = True
            response.message = "disarmed"
            return response

        # Refuse to report success for an arm that cannot possibly have reached
        # the MCU -- a caller must never read "armed" off a dead link.
        if self._serial is None or not self._serial.is_open:
            response.success = False
            response.message = f"serial link to {self._port_name} is not open"
            return response
        if not self._telemetry_ok:
            response.success = False
            response.message = "no telemetry from MCU; refusing to arm"
            return response
        if self._estop:
            response.success = False
            response.message = "E-stop is open; refusing to arm"
            return response

        self._arm_requested = True
        self._arming_until = time.monotonic() + 0.75
        self._linear = 0.0
        self._angular = 0.0
        self._last_cmd_time = time.monotonic()
        response.success = True
        response.message = "arm requested; neutral handshake for 0.75 s"
        return response

    # ------------------------------------------------------------------ serial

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
            # write_timeout matters: without it a stalled VCP blocks this timer
            # callback indefinitely, taking the disarm service down with it.
            self._serial = serial.Serial(
                self._port_name,
                self._baud,
                timeout=0,
                write_timeout=self._write_timeout,
            )
            self._scanner = FrameScanner()
            self._arm_requested = False
            self._mcu_armed = False
            # Telemetry is fresh only once a real frame has arrived on *this*
            # connection. Stamping `now` here would count as fresh telemetry and
            # let /fastrak/arm succeed before the MCU had said anything.
            self._last_telemetry_time = float("-inf")
            self._telemetry_ok = False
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
        except Exception:
            pass
        finally:
            self._serial = None
            self._arm_requested = False
            self._mcu_armed = False
            self._telemetry_ok = False

    # ------------------------------------------------------------------ control

    def _tick(self) -> None:
        now = time.monotonic()
        if self._ensure_serial():
            self._service_link(now)
        self._publish_status(now)

    def _service_link(self, now: float) -> None:
        stale = (now - self._last_cmd_time) > self._cmd_timeout
        moving_allowed = self._arm_requested and now >= self._arming_until and not stale

        if moving_allowed:
            command = mix_twist(self._linear, self._angular, self._track, self._max_wheel)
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
                        self._handle_telemetry(rx, now)
        except Exception as exc:
            self.get_logger().error(f"serial I/O failed: {exc}")
            self._close_serial()
            return

        self._check_telemetry_liveness(now)

    def _check_telemetry_liveness(self, now: float) -> None:
        """The firmware watches the host; nothing watched the firmware.

        A hung MCU keeps emitting its last servo pulse width from the timer
        peripheral, so silence has to be treated as a fault up here too.
        """
        fresh = (now - self._last_telemetry_time) <= self._telemetry_timeout
        if fresh:
            self._telemetry_ok = True
            return

        if self._telemetry_ok:
            self.get_logger().error(
                f"no MCU telemetry for {self._telemetry_timeout:.2f} s; disarming"
            )
        self._telemetry_ok = False
        self._arm_requested = False
        self._mcu_armed = False

    def _handle_telemetry(self, packet: Packet, now: float) -> None:
        self._last_telemetry_time = now

        armed = bool(packet.flags & STATUS_ARMED)
        self._estop = bool(packet.flags & STATUS_ESTOP)
        self._watchdog = bool(packet.flags & STATUS_WATCHDOG)
        self._watchdog_count = packet.aux
        self._applied = (packet.left, packet.right)

        if self._mcu_armed and not armed:
            self.get_logger().warning("MCU disarmed; host arm request cleared")
            self._arm_requested = False
        self._mcu_armed = armed

    # ------------------------------------------------------------------ status

    def _publish_status(self, now: float) -> None:
        if now - self._last_status_pub < STATUS_PERIOD_S:
            return
        self._last_status_pub = now

        linked = self._serial is not None and self._serial.is_open

        status = DiagnosticStatus()
        status.name = "fastrak: drive bridge"
        status.hardware_id = self._port_name

        if not linked:
            status.level = DiagnosticStatus.ERROR
            status.message = "serial link down"
        elif not self._telemetry_ok:
            status.level = DiagnosticStatus.ERROR
            status.message = "no MCU telemetry"
        elif self._estop:
            status.level = DiagnosticStatus.ERROR
            status.message = "E-stop open"
        elif self._watchdog:
            status.level = DiagnosticStatus.ERROR
            status.message = "MCU watchdog tripped"
        elif self._mcu_armed:
            status.level = DiagnosticStatus.OK
            status.message = "armed"
        else:
            status.level = DiagnosticStatus.WARN
            status.message = "disarmed"

        status.values = [
            KeyValue(key="linked", value=str(linked)),
            KeyValue(key="arm_requested", value=str(self._arm_requested)),
            KeyValue(key="mcu_armed", value=str(self._mcu_armed)),
            KeyValue(key="estop", value=str(self._estop)),
            KeyValue(key="watchdog", value=str(self._watchdog)),
            KeyValue(key="watchdog_count", value=str(self._watchdog_count)),
            KeyValue(key="applied_left", value=str(self._applied[0])),
            KeyValue(key="applied_right", value=str(self._applied[1])),
        ]

        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.status = [status]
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
