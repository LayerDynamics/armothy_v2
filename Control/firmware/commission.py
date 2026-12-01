#!/usr/bin/env python3
"""Raspberry Pi 5 bench commissioning CLI for Armothy (J1 + J2).

Provides safe, explicit subcommands for bring-up against the ESP32 motion
controller (armothy-esp32-v2):
  - ping         : verify serial link & print live telemetry packet
  - configure    : push J1/J2 soft limits and following-error thresholds
  - home         : run onboard 2-stage debounced homing on J1, J2, or both
  - jog          : move a single joint to a target angle (deg) with ramp limits
  - sync-move    : coordinated J1+J2 move arriving simultaneously (deg)
  - fk / ik      : offline forward / inverse kinematics checks (meters, deg)
  - move-xyz     : solve IK for distal J3 face (x, y, z in m) and execute sync-move
  - estop        : gravity-safe FAULT_HOLD (or --drop-torque for full disable)
  - clear-fault  : clear ESP32 fault latch (re-homing still required)
  - log          : stream 20 Hz ESP32 telemetry to a JSONL file
"""
import argparse
import json
import math
from pathlib import Path
import sys
import time

from esp32_bridge import ArmothyEsp32Bridge, Esp32Telemetry, SerialLineTransport
from joints import ARMOTHY_JOINTS
from kinematics import fk_j1_j2, ik_j1_j2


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
    j1_deg = math.degrees(ARMOTHY_JOINTS["J1"].steps_to_angle(t.steps[0]))
    j2_deg = math.degrees(ARMOTHY_JOINTS["J2"].steps_to_angle(t.steps[1]))
    print(
        f"ms={t.ms} fault_hold={t.fault_hold} fault={t.fault!r} "
        f"en_grav={t.en_grav} en_other={t.en_other} homed={t.homed} "
        f"J1={j1_deg:+.2f}deg ({t.steps[0]} st, enc={t.enc[0]}) "
        f"J2={j2_deg:+.2f}deg ({t.steps[1]} st, enc={t.enc[1]})"
    )


def _mark_homed_from_telem(bridge: ArmothyEsp32Bridge, t: Esp32Telemetry) -> None:
    """Sync host JointSupervisor state when ESP32 reports axes already homed."""
    for name, idx in bridge.AXIS_INDEX.items():
        if t.homed[idx]:
            sup = bridge.supervisors[name]
            if not sup.homed:
                sup.sync_external_homed(commanded_steps=t.steps[idx])


def _cmd_fk(args: argparse.Namespace) -> int:
    pose = fk_j1_j2(math.radians(args.j1_deg), math.radians(args.j2_deg))
    print(f"Distal J3 face: x={pose.x:.4f} m, y={pose.y:.4f} m, z={pose.z:.4f} m")
    return 0


def _cmd_ik(args: argparse.Namespace) -> int:
    sols = ik_j1_j2(args.x, args.y, args.z)
    for idx, (q1, q2) in enumerate(sols):
        print(f"Branch {idx}: J1={math.degrees(q1):+.2f} deg, J2={math.degrees(q2):+.2f} deg")
    return 0


def _with_bridge(args: argparse.Namespace, fn) -> int:
    transport = SerialLineTransport(port=args.port, baudrate=args.baudrate)
    try:
        bridge = ArmothyEsp32Bridge(transport, ARMOTHY_JOINTS)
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
    print("Pushed J1/J2 soft limits and following-error thresholds.")
    _print_telem(t)
    return 0


def _cmd_home(bridge: ArmothyEsp32Bridge, args: argparse.Namespace) -> int:
    bridge.configure_safety_limits()
    bridge.set_enables(gravity_enabled=True, other_enabled=True)
    joints = ["J1", "J2"] if args.joint == "ALL" else [args.joint]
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


def _cmd_jog(bridge: ArmothyEsp32Bridge, args: argparse.Namespace) -> int:
    t = _wait_telemetry(bridge)
    _mark_homed_from_telem(bridge, t)
    target_rad = math.radians(args.deg)
    speed = math.radians(args.speed_deg_s) if args.speed_deg_s is not None else None
    steps = bridge.move_joint(args.joint, target_rad, speed_rad_s=speed)
    print(f"Commanded {args.joint} -> {args.deg:+.2f} deg ({steps} steps)")
    return 0


def _cmd_sync_move(bridge: ArmothyEsp32Bridge, args: argparse.Namespace) -> int:
    t = _wait_telemetry(bridge)
    _mark_homed_from_telem(bridge, t)
    starts = {
        "J1": ARMOTHY_JOINTS["J1"].steps_to_angle(t.steps[0]),
        "J2": ARMOTHY_JOINTS["J2"].steps_to_angle(t.steps[1]),
    }
    targets = {
        "J1": math.radians(args.j1_deg),
        "J2": math.radians(args.j2_deg),
    }
    traj = bridge.move_synchronized(starts, targets, speed_scale=args.speed_scale)
    print(
        f"Commanded MOVE_SYNC -> J1={args.j1_deg:+.2f} deg, J2={args.j2_deg:+.2f} deg "
        f"(duration={traj.duration_s:.2f} s)"
    )
    return 0


def _cmd_move_xyz(bridge: ArmothyEsp32Bridge, args: argparse.Namespace) -> int:
    t = _wait_telemetry(bridge)
    _mark_homed_from_telem(bridge, t)
    cur_j1 = ARMOTHY_JOINTS["J1"].steps_to_angle(t.steps[0])
    cur_j2 = ARMOTHY_JOINTS["J2"].steps_to_angle(t.steps[1])
    sols = ik_j1_j2(args.x, args.y, args.z)
    # Pick branch closest in joint space to current posture
    best_q1, best_q2 = min(sols, key=lambda q: abs(q[0] - cur_j1) + abs(q[1] - cur_j2))
    traj = bridge.move_synchronized(
        {"J1": cur_j1, "J2": cur_j2},
        {"J1": best_q1, "J2": best_q2},
        speed_scale=args.speed_scale,
    )
    print(
        f"IK -> J1={math.degrees(best_q1):+.2f} deg, J2={math.degrees(best_q2):+.2f} deg "
        f"(duration={traj.duration_s:.2f} s)"
    )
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
    p = argparse.ArgumentParser(description="Armothy Pi 5 <-> ESP32 commissioning CLI")
    p.add_argument("--port", default="/dev/ttyUSB0", help="ESP32 serial device")
    p.add_argument("--baudrate", type=int, default=460800)
    sub = p.add_subparsers(dest="cmd", required=True)

    sp = sub.add_parser("ping", help="Verify link and print one telemetry packet")
    sp.add_argument("--timeout", type=float, default=2.0)

    sub.add_parser("configure", help="Push J1/J2 soft limits and FERR thresholds")

    sp = sub.add_parser("home", help="Run onboard 2-stage debounced homing")
    sp.add_argument("joint", choices=["J1", "J2", "ALL"])
    sp.add_argument("--direction", type=int, choices=[-1, 1], default=-1)
    sp.add_argument("--timeout", type=float, default=30.0)

    sp = sub.add_parser("jog", help="Move a single homed joint to target degrees")
    sp.add_argument("joint", choices=["J1", "J2"])
    sp.add_argument("deg", type=float)
    sp.add_argument("--speed-deg-s", type=float, default=None)

    sp = sub.add_parser("sync-move", help="Time-synchronized J1+J2 move (deg)")
    sp.add_argument("j1_deg", type=float)
    sp.add_argument("j2_deg", type=float)
    sp.add_argument("--speed-scale", type=float, default=0.5)

    sp = sub.add_parser("fk", help="Offline forward kinematics check")
    sp.add_argument("j1_deg", type=float)
    sp.add_argument("j2_deg", type=float)

    sp = sub.add_parser("ik", help="Offline inverse kinematics check")
    sp.add_argument("x", type=float)
    sp.add_argument("y", type=float)
    sp.add_argument("z", type=float)

    sp = sub.add_parser("move-xyz", help="Solve IK and execute synchronized move")
    sp.add_argument("x", type=float)
    sp.add_argument("y", type=float)
    sp.add_argument("z", type=float)
    sp.add_argument("--speed-scale", type=float, default=0.5)

    sp = sub.add_parser("estop", help="Trigger gravity-safe FAULT_HOLD")
    sp.add_argument("--drop-torque", action="store_true")

    sub.add_parser("clear-fault", help="Clear ESP32 fault latch (re-home required)")

    sp = sub.add_parser("log", help="Record 20 Hz telemetry to JSONL")
    sp.add_argument("output", help="Destination JSONL path")
    sp.add_argument("--duration", type=float, default=10.0)
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.cmd == "fk":
        return _cmd_fk(args)
    if args.cmd == "ik":
        return _cmd_ik(args)
    dispatch = {
        "ping": _cmd_ping,
        "configure": _cmd_configure,
        "home": _cmd_home,
        "jog": _cmd_jog,
        "sync-move": _cmd_sync_move,
        "move-xyz": _cmd_move_xyz,
        "estop": _cmd_estop,
        "clear-fault": _cmd_clear_fault,
        "log": _cmd_log,
    }
    return _with_bridge(args, dispatch[args.cmd])


if __name__ == "__main__":
    sys.exit(main())
