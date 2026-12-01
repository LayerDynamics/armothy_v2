"""ROS 2 node bridging ArmothyEsp32Bridge (Pi 5 <-> ESP32) to ROS 2.

Interfaces:
  Publishers:
    - /joint_states          (sensor_msgs/JointState): position & velocity at 20 Hz
    - /armothy/diagnostics   (diagnostic_msgs/DiagnosticArray): fault, enables, homing, encoders
  Subscribers:
    - /armothy/joint_commands   (sensor_msgs/JointState): single-axis ramped MOVE
    - /armothy/joint_trajectory (trajectory_msgs/JointTrajectory): synchronized MOVE_SYNC
  Services:
    - /armothy/home          (std_srvs/Trigger): run onboard 2-stage homing on J1 & J2
    - /armothy/estop         (std_srvs/Trigger): gravity-safe FAULT_HOLD (keeps J2 energized)
    - /armothy/clear_fault   (std_srvs/Trigger): clear fault latch (re-homing still required)
"""
from pathlib import Path
import sys

# Allow importing hardware-independent modules directly from Control/firmware
_FW_DIR = Path(__file__).resolve().parents[3] / "firmware"
if _FW_DIR.is_dir() and str(_FW_DIR) not in sys.path:
    sys.path.insert(0, str(_FW_DIR))

from esp32_bridge import ArmothyEsp32Bridge, Esp32Telemetry, SerialLineTransport  # noqa: E402
from joints import ARMOTHY_JOINTS  # noqa: E402


def main():
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_srvs.srv import Trigger
    from trajectory_msgs.msg import JointTrajectory

    NAME_MAP = {"j1_yaw": "J1", "j2_pitch": "J2"}

    class ArmothyEsp32Node(Node):
        def __init__(self):
            super().__init__("armothy_esp32_node")
            self.declare_parameter("port", "/dev/ttyUSB0")
            self.declare_parameter("baudrate", 460800)
            self.declare_parameter("speed_scale", 0.5)
            port = self.get_parameter("port").get_parameter_value().string_value
            baud = self.get_parameter("baudrate").get_parameter_value().integer_value
            self._speed_scale = self.get_parameter("speed_scale").get_parameter_value().double_value

            self._transport = SerialLineTransport(port=port, baudrate=baud)
            self._bridge = ArmothyEsp32Bridge(self._transport, ARMOTHY_JOINTS)
            self._bridge.configure_safety_limits()
            self._last_telem: Esp32Telemetry | None = None

            self._js_pub = self.create_publisher(JointState, "/joint_states", 10)
            self._diag_pub = self.create_publisher(DiagnosticArray, "/armothy/diagnostics", 10)

            self.create_subscription(JointState, "/armothy/joint_commands", self._on_command, 10)
            self.create_subscription(
                JointTrajectory, "/armothy/joint_trajectory", self._on_trajectory, 10
            )

            self.create_service(Trigger, "/armothy/home", self._srv_home)
            self.create_service(Trigger, "/armothy/estop", self._srv_estop)
            self.create_service(Trigger, "/armothy/clear_fault", self._srv_clear_fault)

            self._timer = self.create_timer(0.05, self._poll)
            self.get_logger().info(f"Armothy ESP32 v2 bridge active on {port} @ {baud}")

        def _sync_homed_flags(self, telem: Esp32Telemetry):
            if telem.fault_hold:
                return
            for name, idx in self._bridge.AXIS_INDEX.items():
                sup = self._bridge.supervisors[name]
                if (
                    telem.homed[idx]
                    and not sup.homed
                    and sup.state.value not in ("fault_hold", "fault_disabled")
                ):
                    sup.sync_external_homed(commanded_steps=telem.steps[idx])

        def _on_command(self, msg: JointState):
            for name, pos in zip(msg.name, msg.position):
                joint = NAME_MAP.get(name)
                if not joint:
                    continue
                try:
                    self._bridge.move_joint(joint, float(pos))
                except Exception as exc:
                    self.get_logger().error(f"Rejected command for {joint}: {exc}")

        def _on_trajectory(self, msg: JointTrajectory):
            if not msg.points:
                return
            # Execute the final target waypoint as a time-synchronized MOVE_SYNC
            point = msg.points[-1]
            targets: dict[str, float] = {}
            for name, pos in zip(msg.joint_names, point.positions):
                joint = NAME_MAP.get(name)
                if joint:
                    targets[joint] = float(pos)
            if "J1" not in targets or "J2" not in targets:
                self.get_logger().warning("Trajectory must include both j1_yaw and j2_pitch")
                return
            if self._last_telem is None:
                self.get_logger().error("No telemetry yet; cannot plan synchronized move")
                return
            starts = {
                "J1": ARMOTHY_JOINTS["J1"].steps_to_angle(self._last_telem.steps[0]),
                "J2": ARMOTHY_JOINTS["J2"].steps_to_angle(self._last_telem.steps[1]),
            }
            try:
                traj = self._bridge.move_synchronized(
                    starts, targets, speed_scale=self._speed_scale
                )
                self.get_logger().info(
                    f"Dispatched MOVE_SYNC (duration={traj.duration_s:.2f}s)"
                )
            except Exception as exc:
                self.get_logger().error(f"Rejected trajectory: {exc}")

        def _srv_home(self, _req, resp):
            try:
                self._bridge.configure_safety_limits()
                self._bridge.set_enables(gravity_enabled=True, other_enabled=True)
                self._bridge.start_homing("J1", direction=-1)
                self._bridge.start_homing("J2", direction=-1)
                resp.success = True
                resp.message = "Started onboard 2-stage homing on J1 and J2."
            except Exception as exc:
                resp.success = False
                resp.message = str(exc)
            return resp

        def _srv_estop(self, _req, resp):
            self._bridge.estop(drop_torque=False)
            resp.success = True
            resp.message = "Triggered gravity-safe FAULT_HOLD (J2 holding torque kept ON)."
            return resp

        def _srv_clear_fault(self, _req, resp):
            self._bridge.clear_fault_and_rehome()
            resp.success = True
            resp.message = "Cleared fault latch; re-homing is required before motion."
            return resp

        def _poll(self):
            self._bridge.ping()
            telem = self._bridge.poll_telemetry()
            if telem is None:
                return
            self._last_telem = telem
            self._sync_homed_flags(telem)

            now = self.get_clock().now().to_msg()
            js = JointState()
            js.header.stamp = now
            js.name = ["j1_yaw", "j2_pitch"]
            js.position = [
                ARMOTHY_JOINTS["J1"].steps_to_angle(telem.steps[0]),
                ARMOTHY_JOINTS["J2"].steps_to_angle(telem.steps[1]),
            ]
            js.velocity = [
                telem.speed_hz[0] * (2.0 * 3.141592653589793 / ARMOTHY_JOINTS["J1"].steps_per_output_rev),
                telem.speed_hz[1] * (2.0 * 3.141592653589793 / ARMOTHY_JOINTS["J2"].steps_per_output_rev),
            ]
            self._js_pub.publish(js)

            diag = DiagnosticArray()
            diag.header.stamp = now
            st = DiagnosticStatus()
            st.name = "armothy_esp32"
            st.level = DiagnosticStatus.ERROR if telem.fault_hold else DiagnosticStatus.OK
            st.message = telem.fault if telem.fault_hold else "OK"
            st.values = [
                KeyValue(key="fault_hold", value=str(telem.fault_hold)),
                KeyValue(key="en_grav", value=str(telem.en_grav)),
                KeyValue(key="en_other", value=str(telem.en_other)),
                KeyValue(key="homed", value=f"{telem.homed[0]},{telem.homed[1]}"),
                KeyValue(key="enc_counts", value=f"{telem.enc[0]},{telem.enc[1]}"),
                KeyValue(key="home_switches", value=f"{telem.home[0]},{telem.home[1]}"),
            ]
            diag.status.append(st)
            self._diag_pub.publish(diag)

        def destroy_node(self):
            self._transport.close()
            super().destroy_node()

    rclpy.init()
    node = ArmothyEsp32Node()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
