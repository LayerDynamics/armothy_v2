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
from joints import ARMOTHY_JOINTS, ARMOTHY_UR_6DOF_JOINTS  # noqa: E402


def main():
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_srvs.srv import Trigger
    from trajectory_msgs.msg import JointTrajectory

    NAME_MAP = {
        "j1_yaw": "J1",
        "j2_pitch": "J2",
        "j3_pitch": "J3",
        "j4_pitch": "J4",
        "j5_yaw": "J5",
        "j6_roll": "J6",
    }
    ORDERED_ROS_JOINTS = ("j1_yaw", "j2_pitch", "j3_pitch", "j4_pitch", "j5_yaw", "j6_roll")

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
            self.get_logger().info(f"Armothy ESP32 v4 6-DOF bridge active on {port} @ {baud}")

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
            point = msg.points[-1]
            targets: dict[str, float] = {}
            grip_mm: float | None = None
            for name, pos in zip(msg.joint_names, point.positions):
                if name == "gripper_left_jaw":
                    grip_mm = max(0.0, min(40.0, float(pos) * 2000.0))
                elif name in NAME_MAP:
                    targets[NAME_MAP[name]] = float(pos)
            if not targets and grip_mm is None:
                return
            try:
                if targets:
                    steps = []
                    for idx, ros_name in enumerate(ORDERED_ROS_JOINTS):
                        j_key = f"J{idx + 1}"
                        cfg = ARMOTHY_UR_6DOF_JOINTS[j_key]
                        if j_key in targets:
                            rad = targets[j_key]
                        elif self._last_telem is not None and idx < len(self._last_telem.steps):
                            rad = cfg.steps_to_angle(self._last_telem.steps[idx])
                        else:
                            rad = 0.0
                        cfg.check_target(rad)
                        steps.append(cfg.angle_to_steps(rad))
                    dur_ms = max(200, int((point.time_from_start.sec + point.time_from_start.nanosec * 1e-9) * 1000))
                    self._bridge.move_all(steps, duration_ms=dur_ms)
                    self.get_logger().info(f"Dispatched 6-DOF MOVE_ALL (duration={dur_ms} ms)")
                if grip_mm is not None:
                    self._bridge.grip(grip_mm)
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
            js.name = list(ORDERED_ROS_JOINTS) + ["gripper_left_jaw", "gripper_right_jaw"]
            js.position = [
                ARMOTHY_UR_6DOF_JOINTS[f"J{k + 1}"].steps_to_angle(
                    telem.steps[k] if k < len(telem.steps) else 0
                )
                for k in range(6)
            ] + [telem.grip_mm / 2000.0, telem.grip_mm / 2000.0]
            js.velocity = [
                (telem.speed_hz[k] if k < len(telem.speed_hz) else 0.0)
                * (2.0 * 3.141592653589793 / ARMOTHY_UR_6DOF_JOINTS[f"J{k + 1}"].steps_per_output_rev)
                for k in range(6)
            ] + [0.0, 0.0]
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
