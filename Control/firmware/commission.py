#!/usr/bin/env python3
"""Raspberry Pi 5 7-DOF bench commissioning CLI for Armothy (armothy-esp32-v5 + Pi 5 GPIO/ADXL345).

Provides safe, explicit subcommands for bring-up against the ESP32 motion
controller (armothy-esp32-v5) and Pi 5 GPIO/I2C peripherals:
  - ping         : verify serial link & print live 7-DOF telemetry packet
  - configure    : push J1..J7 soft limits and following-error thresholds
  - home         : home J1/J2 over serial, or J3..J7 and ALL through the Pi portal
  - jog          : move a single joint (J1..J7) to a target angle (deg) with ramp limits
  - move-all     : time-synchronized 7-DOF MOVE_ALL (deg)
  - sync-move    : coordinated J1+J2 move arriving simultaneously (deg)
  - fk / ik      : offline 7-DOF forward / inverse kinematics checks (meters, deg)
  - move-xyz     : solve 7-DOF IK for gripper TCP (x, y, z in m) and execute MOVE_ALL
  - pi5-status   : inspect Pi 5 J3-J7 optical encoders, home switches, BCM 21 E-Stop, and gripper
  - grip-home    : run safe 2-stage debounced ULN2003 gripper homing against BCM 7
  - grip-set     : command Pi 5 ULN2003 gripper opening in mm (0..40)
  - adxl-check   : configure and sample dual ADXL345 accelerometers (0x53 base, 0x1D upper arm)
  - estop        : gravity-safe FAULT_HOLD (or --drop-torque for full disable)
  - clear-fault  : clear ESP32 fault latch (re-homing still required)
  - log          : stream 20 Hz ESP32 telemetry to a JSONL file
"""
from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import sys
import time
from urllib.request import Request, urlopen
from uuid import uuid4

from adxl345 import ADXL345
from esp32_bridge import ArmothyEsp32Bridge, Esp32Telemetry, SerialLineTransport
from joints import ARMOTHY_UR_7DOF_JOINTS
from kinematics import check_collision, fk_7dof, ik_7dof
from pi5_gpio import Pi5GpioController

ALL_JOINTS = ("J1", "J2", "J3", "J4", "J5", "J6", "J7")


def _wait_telemetry(bridge: ArmothyEsp32Bridge, timeout_s: float = 1.5) -> Esp32Telemetry:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        bridge.ping()
        telem = bridge.poll_telemetry()
        if telem is not None:
            return telem
        time.sleep(0.05)
    raise TimeoutError(f"No telemetry received from ESP32 within {timeout_s:.1f}s")


def _print_telem(t: Esp32Telemetry) -> None:
    degs = [
        f"{j}={math.degrees(ARMOTHY_UR_7DOF_JOINTS[j].steps_to_angle(t.steps[idx] if idx < len(t.steps) else 0)):+.2f}deg"
        for idx, j in enumerate(ALL_JOINTS)
    ]
    print(
        f"ms={t.ms} fault_hold={t.fault_hold} fault={t.fault!r} "
        f"en_grav={t.en_grav} en_other={t.en_other} homed={t.homed} "
        + " ".join(degs)
    )


def _mark_homed_from_telem(bridge: ArmothyEsp32Bridge, t: Esp32Telemetry) -> None:
    for name, idx in bridge.AXIS_INDEX.items():
        if idx < len(t.homed) and t.homed[idx]:
            sup = bridge.supervisors[name]
            if not sup.homed:
                sup.sync_external_homed(commanded_steps=t.steps[idx])


def _cmd_fk(args: argparse.Namespace) -> int:
    q = [math.radians(v) for v in args.degs]
    pose = fk_7dof(q)
    print(f"TCP pose: x={pose.x:.4f} m, y={pose.y:.4f} m, z={pose.z:.4f} m")
    return 0


def _cmd_ik(args: argparse.Namespace) -> int:
    q = ik_7dof(args.x, args.y, args.z)
    degs = [round(math.degrees(v), 2) for v in q]
    viols = check_collision(q)
    print("7-DOF IK (deg):", degs, "| collisions:", viols or "none")
    return 0


def _cmd_pi5_status(args: argparse.Namespace) -> int:
    ctrl = Pi5GpioController(start_worker=False, require_hardware=args.require_hardware)
    try:
        print(json.dumps(ctrl.snapshot().__dict__, indent=2))
    finally:
        ctrl.close()
    return 0


def _cmd_grip_home(args: argparse.Namespace) -> int:
    ctrl = Pi5GpioController(start_worker=True, require_hardware=args.require_hardware)
    try:
        if ctrl.read_ext_estop():
            raise RuntimeError("External E-stop asserted")
        ctrl.home_gripper()
        deadline = time.monotonic() + args.timeout
        while time.monotonic() < deadline:
            snap = ctrl.snapshot()
            if snap.ext_estop_asserted:
                raise RuntimeError("External E-stop asserted")
            if snap.gripper_home_fault:
                raise RuntimeError(f"Gripper homing fault: {snap.gripper_home_fault}")
            if not snap.gripper_homing and snap.gripper_homed:
                print(json.dumps(snap.__dict__, indent=2))
                return 0
            time.sleep(0.05)
        raise TimeoutError("Timed out waiting for gripper homing")
    finally:
        ctrl.close()


def _cmd_grip_set(args: argparse.Namespace) -> int:
    ctrl = Pi5GpioController(start_worker=True, require_hardware=args.require_hardware)
    try:
        if ctrl.read_ext_estop():
            raise RuntimeError("External E-stop asserted")
        target = ctrl.set_gripper_mm(args.mm)
        deadline = time.monotonic() + args.timeout
        while time.monotonic() < deadline:
            snap = ctrl.snapshot()
            if snap.ext_estop_asserted:
                raise RuntimeError("External E-stop asserted")
            if abs(snap.gripper_opening_mm - target) <= 0.05:
                print(json.dumps(snap.__dict__, indent=2))
                return 0
            time.sleep(0.05)
        raise TimeoutError(f"Timed out waiting for gripper to reach {target:.2f} mm")
    finally:
        ctrl.close()


def _cmd_adxl_check(args: argparse.Namespace) -> int:
    from smbus2 import SMBus  # type: ignore

    bus = SMBus(args.i2c_bus)
    try:
        for label, addr in (("base", 0x53), ("upper_arm", 0x1D)):
            drv = ADXL345(bus, address=addr)
            drv.configure()
            time.sleep(0.05)
            batch = drv.read_batch()
            print(f"ADXL345 {label} (0x{addr:02X}): OK, samples={len(batch.acceleration_m_s2)}, last={batch.acceleration_m_s2[-1] if batch.acceleration_m_s2 else None}")
            drv.standby()
    finally:
        bus.close()
    return 0


def _with_bridge(args: argparse.Namespace, fn) -> int:
    transport = SerialLineTransport(port=args.port or "/dev/armothy_esp32", baudrate=args.baudrate)
    try:
        bridge = ArmothyEsp32Bridge(transport, ARMOTHY_UR_7DOF_JOINTS)
        return fn(bridge, args)
    finally:
        transport.close()


def _cmd_ping(bridge: ArmothyEsp32Bridge, args: argparse.Namespace) -> int:
    t = _wait_telemetry(bridge, timeout_s=args.timeout)
    _print_telem(t)
    return 0


def _cmd_configure(bridge: ArmothyEsp32Bridge, args: argparse.Namespace) -> int:
    bridge.configure_safety_limits()
    t = _wait_telemetry(bridge)
    print("Pushed J1..J7 soft limits and following-error thresholds.")
    _print_telem(t)
    return 0


def _portal_home(args: argparse.Namespace) -> int:
    """Let the persistent Pi controller own HOME_JOG, switch sampling and watchdog."""
    client = f"commission-{uuid4().hex}"
    headers = {"Content-Type": "application/json", "X-Client-Id": client,
               "X-Armothy-Token": os.environ.get("ARMOTHY_API_TOKEN", "")}

    def request(path, data=None):
        body = None if data is None else json.dumps(data).encode()
        req = Request(args.portal_url.rstrip("/") + "/api/" + path, data=body, headers=headers)
        with urlopen(req, timeout=2) as response:
            return json.load(response)

    indices = range(7) if args.joint == "ALL" else [ALL_JOINTS.index(args.joint)]
    if not request("lease/acquire", {"client_id": client})["granted"]:
        raise RuntimeError("Another operator has the portal control lease")
    started = False
    try:
        state = request("state")
        if not state["pi5_gpio_hardware_mode"] or not state["connected"] or state["stale_telemetry"]:
            raise RuntimeError("Homing requires live Pi GPIO and fresh ESP32 telemetry")
        if "pi5_homing_axes" not in state:
            raise RuntimeError("Update the Pi portal to expose homing progress")
        started = True
        request("home", {"joint": args.joint, "direction": args.direction})
        deadline = time.monotonic() + args.timeout
        idle_sample = None
        while time.monotonic() < deadline:
            state = request("state")
            if state["fault_hold"] or not state["connected"] or state["stale_telemetry"]:
                raise RuntimeError(f"Homing stopped: {state.get('fault') or 'telemetry unavailable'}")
            if all(ALL_JOINTS[i] not in state["pi5_homing_axes"] and state["homed"][i]
                   and state["mode"][i] == 0 and state["joints"][ALL_JOINTS[i]]["steps"] == 0
                   for i in indices):
                if idle_sample is not None and state["ms"] != idle_sample:
                    print(f"{args.joint} homed via Pi portal.")
                    return 0
                idle_sample = state["ms"]
            else:
                idle_sample = None
            time.sleep(0.05)
        raise TimeoutError(f"Timed out waiting for {args.joint} homing")
    except (Exception, KeyboardInterrupt):
        if started:
            request("estop", {})
        raise
    finally:
        request("lease/release", {"client_id": client})


def _cmd_home(bridge: ArmothyEsp32Bridge, args: argparse.Namespace) -> int:
    joints = [args.joint]
    if any(j not in ("J1", "J2") for j in joints):
        raise RuntimeError(f"{args.joint} homing is coordinated by Pi 5 GPIO via the web-portal daemon (/api/home)")
    bridge.configure_safety_limits()
    bridge.set_enables(gravity_enabled=True, other_enabled=True)
    for j in joints:
        print(f"Homing {j} (dir={args.direction:+d})...")
        bridge.start_homing(j, direction=args.direction)
        deadline = time.monotonic() + args.timeout
        while time.monotonic() < deadline:
            bridge.ping()
            t = bridge.poll_telemetry()
            if t is not None:
                idx = bridge.AXIS_INDEX[j]
                if t.fault_hold:
                    _print_telem(t)
                    raise RuntimeError(f"ESP32 entered FAULT_HOLD during homing: {t.fault}")
                if t.homed[idx] and t.mode[idx] == 0:
                    print(f"{j} homed.")
                    _print_telem(t)
                    break
            time.sleep(0.05)
        else:
            raise TimeoutError(f"Timed out waiting for {j} to complete homing")
    return 0


def _wait_for_arrival(bridge: ArmothyEsp32Bridge, command: str, targets: dict[int, int],
                      planned_s: float) -> None:
    # Allow acceleration, serial latency and feedback polling beyond nominal travel time.
    deadline = time.monotonic() + 2.0 * planned_s + 3.0
    acknowledged = False
    try:
        while time.monotonic() < deadline:
            bridge.ping()
            packet = bridge.poll_telemetry()
            previously_acknowledged = acknowledged
            for reply in bridge.drain_replies():
                if reply["type"] == "err":
                    raise RuntimeError(f"{command} rejected: {reply.get('msg')}")
                if reply["type"] == "boot":
                    raise RuntimeError(f"ESP32 restarted during {command}")
                if reply.get("cmd") == command and reply["type"] == "ack":
                    acknowledged = True
            if packet is not None:
                if packet.fault_hold:
                    raise RuntimeError(f"{command} stopped: {packet.fault}")
                if previously_acknowledged and all(
                    i < min(len(packet.steps), len(packet.mode)) and
                    packet.steps[i] == target and packet.mode[i] == 0
                    for i, target in targets.items()
                ):
                    return
            time.sleep(0.02)
        raise TimeoutError(f"{command} did not confirm arrival before timeout")
    except (RuntimeError, TimeoutError, KeyboardInterrupt):
        bridge.estop(drop_torque=False)
        raise


def _cmd_jog(bridge: ArmothyEsp32Bridge, args: argparse.Namespace) -> int:
    t = _wait_telemetry(bridge)
    _mark_homed_from_telem(bridge, t)
    target_rad = math.radians(args.deg)
    speed = math.radians(args.speed_deg_s) if args.speed_deg_s is not None else None
    idx = bridge.AXIS_INDEX[args.joint]
    cfg = bridge.configs[args.joint]
    bridge.drain_replies()
    steps = bridge.move_joint(args.joint, target_rad, speed_rad_s=speed)
    rate = speed if speed is not None else cfg.max_speed_rad_s
    planned_s = abs(target_rad - cfg.steps_to_angle(t.steps[idx])) / rate + rate / cfg.max_accel_rad_s2
    _wait_for_arrival(bridge, "MOVE", {idx: steps}, planned_s)
    print(f"Completed {args.joint} -> {args.deg:+.2f} deg ({steps} steps)")
    return 0


def _cmd_move_all(bridge: ArmothyEsp32Bridge, args: argparse.Namespace) -> int:
    t = _wait_telemetry(bridge)
    _mark_homed_from_telem(bridge, t)
    rads = [math.radians(d) for d in args.degs]
    viols = check_collision(rads)
    if viols:
        raise ValueError("Collision check failed: " + "; ".join(viols))
    steps = [ARMOTHY_UR_7DOF_JOINTS[f"J{k+1}"].angle_to_steps(rads[k]) for k in range(7)]
    bridge.drain_replies()
    bridge.move_all(steps, duration_ms=args.duration_ms)
    _wait_for_arrival(bridge, "MOVE_ALL", dict(enumerate(steps)), args.duration_ms / 1000)
    print(f"Completed 7-DOF MOVE_ALL -> {args.degs} deg (duration={args.duration_ms} ms)")
    return 0


def _cmd_sync_move(bridge: ArmothyEsp32Bridge, args: argparse.Namespace) -> int:
    t = _wait_telemetry(bridge)
    _mark_homed_from_telem(bridge, t)
    starts = {
        "J1": ARMOTHY_UR_7DOF_JOINTS["J1"].steps_to_angle(t.steps[0]),
        "J2": ARMOTHY_UR_7DOF_JOINTS["J2"].steps_to_angle(t.steps[1]),
    }
    targets = {"J1": math.radians(args.j1_deg), "J2": math.radians(args.j2_deg)}
    bridge.drain_replies()
    traj = bridge.move_synchronized(starts, targets, speed_scale=args.speed_scale)
    steps = {bridge.AXIS_INDEX[j]: bridge.configs[j].angle_to_steps(q) for j, q in targets.items()}
    _wait_for_arrival(bridge, "MOVE_SYNC", steps, traj.duration_s)
    print(f"Completed MOVE_SYNC -> J1={args.j1_deg:+.2f} deg, J2={args.j2_deg:+.2f} deg (duration={traj.duration_s:.2f} s)")
    return 0


def _cmd_move_xyz(bridge: ArmothyEsp32Bridge, args: argparse.Namespace) -> int:
    t = _wait_telemetry(bridge)
    _mark_homed_from_telem(bridge, t)
    q = ik_7dof(args.x, args.y, args.z)
    viols = check_collision(q)
    if viols:
        raise ValueError("Collision check failed: " + "; ".join(viols))
    steps = [ARMOTHY_UR_7DOF_JOINTS[f"J{k+1}"].angle_to_steps(q[k]) for k in range(7)]
    bridge.drain_replies()
    bridge.move_all(steps, duration_ms=args.duration_ms)
    _wait_for_arrival(bridge, "MOVE_ALL", dict(enumerate(steps)), args.duration_ms / 1000)
    print("IK -> MOVE_ALL (deg):", [round(math.degrees(v), 2) for v in q])
    return 0


def _cmd_estop(bridge: ArmothyEsp32Bridge, args: argparse.Namespace) -> int:
    bridge.estop(drop_torque=args.drop_torque)
    print("Sent ESTOP_DROP" if args.drop_torque else "Sent gravity-safe ESTOP (FAULT_HOLD)")
    return 0


def _cmd_clear_fault(bridge: ArmothyEsp32Bridge, args: argparse.Namespace) -> int:
    bridge.clear_fault_and_rehome()
    print("Cleared ESP32 fault latch; re-homing is required before motion.")
    return 0


def _cmd_log(bridge: ArmothyEsp32Bridge, args: argparse.Namespace) -> int:
    out_path = Path(args.output)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    deadline = time.monotonic() + args.duration
    count = 0
    with out_path.open("w", encoding="utf-8") as fh:
        while time.monotonic() < deadline:
            bridge.ping()
            t = bridge.poll_telemetry()
            if t is not None:
                fh.write(json.dumps(t.__dict__) + "\n")
                count += 1
            time.sleep(0.05)
    print(f"Logged {count} telemetry packets to {out_path}")
    return 0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Armothy 7-DOF Pi 5 <-> ESP32 commissioning CLI")
    p.add_argument("--portal-url", default="http://127.0.0.1:8080", help="Pi portal for switch-coordinated homing")
    p.add_argument("--port", default=None, help="ESP32 serial device")
    p.add_argument("--baudrate", type=int, default=460800)
    sub = p.add_subparsers(dest="cmd", required=True)

    sp = sub.add_parser("ping", help="Verify link and print one telemetry packet")
    sp.add_argument("--timeout", type=float, default=2.0)

    sub.add_parser("configure", help="Push J1..J7 soft limits and FERR thresholds")

    sp = sub.add_parser("home", help="Run onboard 2-stage debounced homing")
    sp.add_argument("joint", choices=[*ALL_JOINTS, "ALL"])
    sp.add_argument("--direction", type=int, choices=[-1, 1], default=-1)
    sp.add_argument("--timeout", type=float, default=30.0)

    sp = sub.add_parser("jog", help="Move a single homed joint (J1..J7) to target degrees")
    sp.add_argument("joint", choices=list(ALL_JOINTS))
    sp.add_argument("deg", type=float)
    sp.add_argument("--speed-deg-s", type=float, default=None)

    sp = sub.add_parser("move-all", help="Time-synchronized 7-DOF MOVE_ALL (7 angles in deg)")
    sp.add_argument("degs", type=float, nargs=7)
    sp.add_argument("--duration-ms", type=int, default=1500)

    sp = sub.add_parser("sync-move", help="Time-synchronized J1+J2 move (deg)")
    sp.add_argument("j1_deg", type=float)
    sp.add_argument("j2_deg", type=float)
    sp.add_argument("--speed-scale", type=float, default=0.5)

    sp = sub.add_parser("fk", help="Offline 7-DOF forward kinematics check (7 angles in deg)")
    sp.add_argument("degs", type=float, nargs=7)

    sp = sub.add_parser("ik", help="Offline 7-DOF inverse kinematics check")
    sp.add_argument("x", type=float)
    sp.add_argument("y", type=float)
    sp.add_argument("z", type=float)

    sp = sub.add_parser("move-xyz", help="Solve 7-DOF IK and execute MOVE_ALL")
    sp.add_argument("x", type=float)
    sp.add_argument("y", type=float)
    sp.add_argument("z", type=float)
    sp.add_argument("--duration-ms", type=int, default=1500)

    sp = sub.add_parser("pi5-status", help="Inspect Pi 5 GPIO encoders, home switches, BCM 21 E-Stop, gripper")
    sp.add_argument("--require-hardware", action="store_true")

    sp = sub.add_parser("grip-home", help="Run safe 2-stage ULN2003 gripper homing against BCM 7")
    sp.add_argument("--require-hardware", action="store_true")
    sp.add_argument("--timeout", type=float, default=15.0)

    sp = sub.add_parser("grip-set", help="Set Pi 5 ULN2003 gripper opening in mm (0..40)")
    sp.add_argument("mm", type=float)
    sp.add_argument("--timeout", type=float, default=15.0)
    sp.add_argument("--require-hardware", action="store_true")

    sp = sub.add_parser("adxl-check", help="Verify dual ADXL345 accelerometers on I2C")
    sp.add_argument("--i2c-bus", type=int, default=1)

    sp = sub.add_parser("estop", help="Trigger gravity-safe FAULT_HOLD")
    sp.add_argument("--drop-torque", action="store_true")

    sub.add_parser("clear-fault", help="Clear ESP32 fault latch (re-home required)")

    sp = sub.add_parser("log", help="Record 20 Hz telemetry to JSONL")
    sp.add_argument("output", help="Destination JSONL path")
    sp.add_argument("--duration", type=float, default=10.0)
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.cmd == "home" and args.joint not in ("J1", "J2"):
        if args.port is not None:
            raise ValueError("For Pi-coordinated homing select the Pi with --portal-url instead of --port")
        return _portal_home(args)
    offline = {
        "fk": _cmd_fk,
        "ik": _cmd_ik,
        "pi5-status": _cmd_pi5_status,
        "grip-home": _cmd_grip_home,
        "grip-set": _cmd_grip_set,
        "adxl-check": _cmd_adxl_check,
    }
    if args.cmd in offline:
        return offline[args.cmd](args)
    dispatch = {
        "ping": _cmd_ping,
        "configure": _cmd_configure,
        "home": _cmd_home,
        "jog": _cmd_jog,
        "move-all": _cmd_move_all,
        "sync-move": _cmd_sync_move,
        "move-xyz": _cmd_move_xyz,
        "estop": _cmd_estop,
        "clear-fault": _cmd_clear_fault,
        "log": _cmd_log,
    }
    return _with_bridge(args, dispatch[args.cmd])


if __name__ == "__main__":
    sys.exit(main())
