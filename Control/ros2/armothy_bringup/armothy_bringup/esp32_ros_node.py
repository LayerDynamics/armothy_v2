"""ROS 2 node bridging Armothy 7-DOF (ESP32 + Pi 5 GPIO/ADXL345) to ROS 2.

Supports two transport modes:
  1. Unified daemon mode (portal_url != ""): talks to the Pi 5 web-portal daemon
     over local HTTP so ROS 2 and the Web Portal share one hardware owner cleanly.
  2. Direct hardware mode (portal_url == ""): opens ESP32 serial + Pi5GpioController
     directly (J1-J7 + ULN2003 gripper + BCM 21 External E-Stop).

Interfaces:
  Publishers:
    - /joint_states          (sensor_msgs/JointState): J1..J7 + gripper at 20 Hz
    - /armothy/diagnostics   (diagnostic_msgs/DiagnosticArray): fault, enables, homing, encoders, E-Stop
  Subscribers:
    - /armothy/joint_commands   (sensor_msgs/JointState): single-axis ramped MOVE (J1..J7 + gripper)
    - /armothy/joint_trajectory (trajectory_msgs/JointTrajectory): synchronized 7-DOF MOVE_ALL + gripper
  Services (std_srvs/Trigger):
    - /armothy/home          : home all 7 joints (J1/J2 onboard ESP32, J3-J7 via Pi 5)
    - /armothy/home_gripper  : safe 2-stage homing of Pi 5 ULN2003 gripper against BCM 7
    - /armothy/estop         : gravity-safe FAULT_HOLD (keeps EN_GRAVITY ON, stops gripper)
    - /armothy/clear_fault   : clear fault latch (re-homing still required)
"""
import math
import os
from pathlib import Path
import sys
import threading
import time


def _ensure_firmware_on_path() -> None:
    """Add bundled or overridden Control/firmware modules to sys.path."""
    candidates: list[Path] = []
    if env_dir := os.environ.get("ARMOTHY_FIRMWARE_DIR"):
        candidates.append(Path(env_dir))
    try:
        from ament_index_python.packages import get_package_share_directory

        candidates.append(Path(get_package_share_directory("armothy_bringup")) / "firmware")
    except Exception:
        pass
    for candidate in candidates:
        if candidate.is_dir() and str(candidate) not in sys.path:
            sys.path.insert(0, str(candidate))
            return


_ensure_firmware_on_path()

from esp32_bridge import ArmothyEsp32Bridge, Esp32Telemetry, SerialLineTransport  # noqa: E402
from joints import ARMOTHY_UR_7DOF_JOINTS  # noqa: E402
from pi5_gpio import Pi5GpioController  # noqa: E402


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
        "j3_roll": "J3",
        "j4_pitch": "J4",
        "j5_pitch": "J5",
        "j6_yaw": "J6",
        "j7_roll": "J7",
    }
    ORDERED_ROS_JOINTS = ("j1_yaw", "j2_pitch", "j3_roll", "j4_pitch", "j5_pitch", "j6_yaw", "j7_roll")

    class ArmothyEsp32Node(Node):
        def __init__(self):
            super().__init__("armothy_esp32_node")
            self.declare_parameter("port", "/dev/armothy_esp32")
            self.declare_parameter("baudrate", 460800)
            self.declare_parameter("speed_scale", 0.5)
            self.declare_parameter("pi5_gpio", True)
            self.declare_parameter("pi5_require_hardware", False)
            self.declare_parameter("portal_url", "")
            port = self.get_parameter("port").get_parameter_value().string_value
            baud = self.get_parameter("baudrate").get_parameter_value().integer_value
            use_pi5 = self.get_parameter("pi5_gpio").get_parameter_value().bool_value
            req_hw = self.get_parameter("pi5_require_hardware").get_parameter_value().bool_value
            self._portal_url = self.get_parameter("portal_url").get_parameter_value().string_value.rstrip("/")
            self._speed_scale = self.get_parameter("speed_scale").get_parameter_value().double_value

            self._transport = None
            self._bridge = None
            self._pi5_gpio = None
            self._http = None
            self._last_telem: Esp32Telemetry | None = None
            self._pi5_homing: dict[str, dict] = {}
            self._traj_lock = threading.Lock()
            self._traj_cancel: threading.Event | None = None
            self._traj_thread: threading.Thread | None = None

            if self._portal_url:
                import httpx

                self._http = httpx.Client(base_url=self._portal_url, timeout=3.0, headers={"X-Client-Id": "ros2-node"})
                self.get_logger().info(f"Armothy ROS 2 node using unified Pi 5 daemon at {self._portal_url}")
            else:
                self._transport = SerialLineTransport(port=port, baudrate=baud)
                self._bridge = ArmothyEsp32Bridge(self._transport, ARMOTHY_UR_7DOF_JOINTS)
                self._bridge.configure_safety_limits()
                if use_pi5:
                    self._pi5_gpio = Pi5GpioController(
                        require_hardware=req_hw,
                        on_ext_estop=lambda: self._bridge.estop(drop_torque=False) if self._bridge else None,
                    )
                self.get_logger().info(
                    f"Armothy ESP32 v5 7-DOF bridge active on {port} @ {baud} (pi5_gpio={use_pi5})"
                )

            self._js_pub = self.create_publisher(JointState, "/joint_states", 10)
            self._diag_pub = self.create_publisher(DiagnosticArray, "/armothy/diagnostics", 10)

            self.create_subscription(JointState, "/armothy/joint_commands", self._on_command, 10)
            self.create_subscription(
                JointTrajectory, "/armothy/joint_trajectory", self._on_trajectory, 10
            )

            self.create_service(Trigger, "/armothy/home", self._srv_home)
            self.create_service(Trigger, "/armothy/home_gripper", self._srv_home_gripper)
            self.create_service(Trigger, "/armothy/estop", self._srv_estop)
            self.create_service(Trigger, "/armothy/clear_fault", self._srv_clear_fault)

            self._timer = self.create_timer(0.05, self._poll)

        def _sync_homed_flags(self, telem: Esp32Telemetry):
            if telem.fault_hold or self._bridge is None:
                return
            for name, idx in self._bridge.AXIS_INDEX.items():
                sup = self._bridge.supervisors[name]
                if (
                    idx < len(telem.homed)
                    and telem.homed[idx]
                    and not sup.homed
                    and sup.state.value not in ("fault_hold", "fault_disabled")
                ):
                    sup.sync_external_homed(commanded_steps=telem.steps[idx])

        @staticmethod
        def _jaw_pos_to_mm(pos: float) -> float:
            return max(0.0, min(40.0, 40.0 - float(pos) * 2000.0))

        @staticmethod
        def _mm_to_jaw_pos(grip_mm: float) -> float:
            return max(0.0, min(0.020, (40.0 - float(grip_mm)) * 0.0005))

        def _effective_speed_scale(self) -> float:
            return max(0.05, min(1.0, float(self._speed_scale)))

        def _cancel_trajectory(self):
            with self._traj_lock:
                if self._traj_cancel is not None:
                    self._traj_cancel.set()

        def _set_gripper_mm(self, opening_mm: float):
            if self._http is not None:
                self._http.post("/api/gripper", json={"opening_mm": opening_mm}).raise_for_status()
            elif self._pi5_gpio is not None:
                self._pi5_gpio.set_gripper_mm(opening_mm)
            elif self._bridge is not None:
                self._bridge.grip(opening_mm)

        def _on_command(self, msg: JointState):
            speed_scale = self._effective_speed_scale()
            for name, pos in zip(msg.name, msg.position):
                if name == "gripper_left_jaw":
                    try:
                        self._set_gripper_mm(self._jaw_pos_to_mm(pos))
                    except Exception as exc:
                        self.get_logger().error(f"Rejected gripper command: {exc}")
                    continue
                joint = NAME_MAP.get(name)
                if not joint:
                    continue
                try:
                    cfg = ARMOTHY_UR_7DOF_JOINTS[joint]
                    if self._http is not None:
                        self._http.post(
                            "/api/move",
                            json={
                                "joint": joint,
                                "deg": math.degrees(float(pos)),
                                "speed_deg_s": math.degrees(cfg.max_speed_rad_s * speed_scale),
                            },
                        ).raise_for_status()
                    elif self._bridge is not None:
                        self._bridge.move_joint(
                            joint,
                            float(pos),
                            speed_rad_s=cfg.max_speed_rad_s * speed_scale,
                            accel_rad_s2=cfg.max_accel_rad_s2 * speed_scale,
                        )
                except Exception as exc:
                    self.get_logger().error(f"Rejected command for {joint}: {exc}")

        def _dispatch_trajectory_point(self, joint_names: list[str], point, dur_ms: int):
            targets: dict[str, float] = {}
            grip_mm: float | None = None
            for name, pos in zip(joint_names, point.positions):
                if name == "gripper_left_jaw":
                    grip_mm = self._jaw_pos_to_mm(pos)
                elif name in NAME_MAP:
                    targets[NAME_MAP[name]] = float(pos)
            if not targets and grip_mm is None:
                return
            if targets:
                if self._http is not None:
                    state = self._http.get("/api/state").json()
                    degs = list(state.get("joints_7dof_deg", [0.0] * 7))
                    for idx in range(7):
                        j_key = f"J{idx + 1}"
                        if j_key in targets:
                            degs[idx] = math.degrees(targets[j_key])
                    self._http.post("/api/move-all", json={"degs": degs, "duration_ms": dur_ms}).raise_for_status()
                elif self._bridge is not None:
                    steps = []
                    for idx in range(7):
                        j_key = f"J{idx + 1}"
                        cfg = ARMOTHY_UR_7DOF_JOINTS[j_key]
                        if j_key in targets:
                            rad = targets[j_key]
                        elif self._last_telem is not None and idx < len(self._last_telem.steps):
                            rad = cfg.steps_to_angle(self._last_telem.steps[idx])
                        else:
                            rad = 0.0
                        cfg.check_target(rad)
                        steps.append(cfg.angle_to_steps(rad))
                    self._bridge.move_all(steps, duration_ms=dur_ms)
            if grip_mm is not None:
                self._set_gripper_mm(grip_mm)

        def _on_trajectory(self, msg: JointTrajectory):
            if not msg.points:
                return
            self._cancel_trajectory()
            cancel_ev = threading.Event()
            with self._traj_lock:
                self._traj_cancel = cancel_ev
            speed_scale = self._effective_speed_scale()
            joint_names = list(msg.joint_names)
            points = list(msg.points)

            def _run_traj():
                prev_t = 0.0
                for idx, point in enumerate(points):
                    if cancel_ev.is_set():
                        return
                    t_s = float(point.time_from_start.sec) + float(point.time_from_start.nanosec) * 1e-9
                    dt_s = max(0.2, (t_s - prev_t) / speed_scale)
                    prev_t = t_s
                    dur_ms = max(200, int(round(dt_s * 1000.0)))
                    if idx > 0 and self._bridge is not None:
                        deadline = time.monotonic() + max(0.5, dt_s + 0.5)
                        while not cancel_ev.is_set() and time.monotonic() < deadline:
                            telem = self._last_telem
                            if telem is not None and len(telem.mode) >= 7 and all(m == 0 for m in telem.mode[:7]):
                                break
                            cancel_ev.wait(0.02)
                    if cancel_ev.is_set():
                        return
                    try:
                        self._dispatch_trajectory_point(joint_names, point, dur_ms)
                        self.get_logger().info(
                            f"Dispatched 7-DOF MOVE_ALL waypoint {idx + 1}/{len(points)} (duration={dur_ms} ms)"
                        )
                    except Exception as exc:
                        self.get_logger().error(f"Rejected trajectory waypoint {idx + 1}: {exc}")
                        return
                    if idx + 1 < len(points):
                        cancel_ev.wait(dur_ms / 1000.0)

            self._traj_thread = threading.Thread(target=_run_traj, daemon=True)
            self._traj_thread.start()

        def _srv_home(self, _req, resp):
            try:
                self._cancel_trajectory()
                if self._http is not None:
                    self._http.post("/api/home", json={"joint": "ALL", "direction": -1}).raise_for_status()
                    resp.message = "Started 7-DOF homing via unified Pi 5 controller daemon."
                elif self._bridge is not None:
                    self._pi5_homing.clear()
                    self._bridge.configure_safety_limits()
                    self._bridge.set_enables(gravity_enabled=True, other_enabled=True)
                    self._bridge.start_homing("J1", direction=-1)
                    self._bridge.start_homing("J2", direction=-1)
                    if self._pi5_gpio is not None:
                        for j_name in ("J3", "J4", "J5", "J6", "J7"):
                            cfg = ARMOTHY_UR_7DOF_JOINTS[j_name]
                            self._bridge.supervisors[j_name].start_homing()
                            app_hz = cfg.step_rate_hz(math.radians(10.0))
                            back_hz = cfg.step_rate_hz(math.radians(3.0))
                            lo = cfg.angle_to_steps(cfg.min_angle_rad)
                            hi = cfg.angle_to_steps(cfg.max_angle_rad)
                            max_app = int(math.ceil(max(1, abs(hi - lo)) * 1.1))
                            max_back = max(100, abs(cfg.angle_to_steps(math.radians(15.0))))
                            self._pi5_homing[j_name] = {
                                "stage": "approach",
                                "deadline_s": time.monotonic() + (max_app / max(1.0, app_hz)) + 3.0,
                                "direction": -1,
                                "backoff_hz": back_hz,
                                "max_backoff_steps": max_back,
                            }
                            self._bridge.home_jog(j_name, direction=-1, speed_hz=app_hz, max_steps=max_app, stage=0)
                        resp.message = "Started 7-DOF homing (J1/J2 onboard ESP32, J3-J7 via Pi 5 GPIO)."
                    else:
                        resp.message = "Started onboard 2-stage homing on J1 and J2 (enable pi5_gpio or portal_url for J3-J7)."
                resp.success = True
            except Exception as exc:
                resp.success = False
                resp.message = str(exc)
            return resp

        def _srv_home_gripper(self, _req, resp):
            try:
                if self._http is not None:
                    self._http.post("/api/gripper/home").raise_for_status()
                elif self._pi5_gpio is not None:
                    self._pi5_gpio.home_gripper()
                else:
                    raise RuntimeError("Pi 5 GPIO driver is not enabled")
                resp.success = True
                resp.message = "Started safe 2-stage ULN2003 gripper homing against BCM 7."
            except Exception as exc:
                resp.success = False
                resp.message = str(exc)
            return resp

        def _srv_estop(self, _req, resp):
            self._cancel_trajectory()
            self._pi5_homing.clear()
            if self._http is not None:
                self._http.post("/api/estop")
            else:
                if self._pi5_gpio is not None:
                    self._pi5_gpio.emergency_stop()
                if self._bridge is not None:
                    self._bridge.estop(drop_torque=False)
            resp.success = True
            resp.message = "Triggered gravity-safe FAULT_HOLD (EN_GRAVITY kept ON, ULN2003 gripper stopped)."
            return resp

        def _srv_clear_fault(self, _req, resp):
            if self._http is not None:
                self._http.post("/api/clear-fault")
            elif self._bridge is not None:
                if self._pi5_gpio is not None:
                    self._pi5_gpio.clear_encoder_faults()
                self._bridge.clear_fault_and_rehome()
            resp.success = True
            resp.message = "Cleared fault latch; re-homing is required before motion."
            return resp

        def _poll(self):
            now = self.get_clock().now().to_msg()
            if self._http is not None:
                try:
                    snap = self._http.get("/api/state").json()
                except Exception as exc:
                    self.get_logger().warning(f"Portal poll failed: {exc}")
                    return
                import math

                js = JointState()
                js.header.stamp = now
                js.name = list(ORDERED_ROS_JOINTS)
                grip_mm = snap.get("gripper", {}).get("opening_mm")
                js.position = [
                    math.radians(float(snap.get("joints_7dof_deg", [0.0] * 7)[k])) for k in range(7)
                ]
                js.velocity = [0.0] * 7
                if grip_mm is not None:
                    jaw_pos = self._mm_to_jaw_pos(grip_mm)
                    js.name.extend(["gripper_left_jaw", "gripper_right_jaw"])
                    js.position.extend([jaw_pos, jaw_pos])
                    js.velocity.extend([0.0, 0.0])
                self._js_pub.publish(js)

                diag = DiagnosticArray()
                diag.header.stamp = now
                st = DiagnosticStatus()
                st.name = "armothy_pi5_daemon"
                st.level = DiagnosticStatus.ERROR if snap.get("fault_hold") else DiagnosticStatus.OK
                st.message = str(snap.get("fault") or "OK")
                raw_homed = snap.get("homed", [])
                homed_bits = [bool(raw_homed[i]) if i < len(raw_homed) else False for i in range(7)]
                st.values = [
                    KeyValue(key="fault_hold", value=str(snap.get("fault_hold"))),
                    KeyValue(key="ext_estop", value=str(snap.get("ext_estop_asserted"))),
                    KeyValue(key="pi5_gpio_hardware_mode", value=str(snap.get("pi5_gpio_hardware_mode"))),
                    KeyValue(key="homed", value=",".join(str(h) for h in homed_bits)),
                ]
                diag.status.append(st)
                self._diag_pub.publish(diag)
                return

            assert self._bridge is not None
            self._bridge.ping()
            telem = self._bridge.poll_telemetry()
            if telem is None:
                return
            self._last_telem = telem
            self._sync_homed_flags(telem)
            pi5_snap = self._pi5_gpio.snapshot() if self._pi5_gpio is not None else None
            if self._pi5_homing and self._pi5_gpio is not None and not telem.fault_hold:
                now_s = time.monotonic()
                switches = pi5_snap.home_switches if pi5_snap is not None else {}
                for j_name, h_state in list(self._pi5_homing.items()):
                    pressed = bool(switches.get(j_name, False))
                    if h_state["stage"] == "approach" and pressed:
                        self._bridge.stop_axis(j_name)
                        self._bridge.home_jog(
                            j_name,
                            direction=-h_state["direction"],
                            speed_hz=h_state["backoff_hz"],
                            max_steps=h_state["max_backoff_steps"],
                            stage=1,
                        )
                        h_state["stage"] = "backoff"
                        h_state["deadline_s"] = now_s + (h_state["max_backoff_steps"] / max(1.0, h_state["backoff_hz"])) + 2.0
                    elif h_state["stage"] == "backoff" and not pressed:
                        self._bridge.stop_axis(j_name)
                        self._bridge.zero_axis(j_name)
                        self._bridge.supervisors[j_name].sync_external_homed(0)
                        del self._pi5_homing[j_name]
                    elif now_s > h_state["deadline_s"]:
                        self._bridge.estop(drop_torque=False)
                        self._pi5_homing.clear()
                        self.get_logger().error(f"Homing timeout on {j_name}; triggered gravity-safe FAULT_HOLD")
                        break
            grip_mm = pi5_snap.gripper_opening_mm if pi5_snap is not None else telem.grip_mm

            js = JointState()
            js.header.stamp = now
            js.name = list(ORDERED_ROS_JOINTS)
            js.position = [
                ARMOTHY_UR_7DOF_JOINTS[f"J{k + 1}"].steps_to_angle(
                    telem.steps[k] if k < len(telem.steps) else 0
                )
                for k in range(7)
            ]
            js.velocity = [
                (telem.speed_hz[k] if k < len(telem.speed_hz) else 0.0)
                * (2.0 * 3.141592653589793 / ARMOTHY_UR_7DOF_JOINTS[f"J{k + 1}"].steps_per_output_rev)
                for k in range(7)
            ]
            if grip_mm is not None:
                jaw_pos = self._mm_to_jaw_pos(grip_mm)
                js.name.extend(["gripper_left_jaw", "gripper_right_jaw"])
                js.position.extend([jaw_pos, jaw_pos])
                js.velocity.extend([0.0, 0.0])
            self._js_pub.publish(js)

            diag = DiagnosticArray()
            diag.header.stamp = now
            st = DiagnosticStatus()
            st.name = "armothy_esp32"
            st.level = DiagnosticStatus.ERROR if telem.fault_hold else DiagnosticStatus.OK
            st.message = telem.fault if telem.fault_hold else "OK"
            homed_bits = [telem.homed[i] if i < len(telem.homed) else False for i in range(7)]
            st.values = [
                KeyValue(key="fault_hold", value=str(telem.fault_hold)),
                KeyValue(key="en_grav", value=str(telem.en_grav)),
                KeyValue(key="en_other", value=str(telem.en_other)),
                KeyValue(key="homed", value=",".join(str(h) for h in homed_bits)),
                KeyValue(key="ext_estop", value=str(pi5_snap.ext_estop_asserted if pi5_snap else False)),
                KeyValue(key="pi5_gpio_hardware_mode", value=str(pi5_snap.hardware_mode if pi5_snap else False)),
            ]
            diag.status.append(st)
            self._diag_pub.publish(diag)

        def destroy_node(self):
            self._cancel_trajectory()
            if self._pi5_gpio is not None:
                self._pi5_gpio.close()
            if self._transport is not None:
                self._transport.close()
            if self._http is not None:
                self._http.close()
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
