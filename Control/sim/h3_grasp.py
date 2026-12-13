"""Offline H3 free-vial benchmark. No hardware or motion interface.

The estimator assumes a single known upright 28 x 50 mm cylinder near the
nominal pick position. Only the scene setup and scoring see the supplied
offset. Ideal joint positions and timed simulated ToF grids at hover
drive the local correction. Contact uses the workbench jaw proxies.
"""

import argparse
import copy
import json
import mujoco as mj
import numpy as np
from workbench_vision import CLOSE_FOCUS, FOLDED, OBLIQUE, OBLIQUE_PROFILES, Workbench, vision_plant
from vial_silhouette import silhouette, consensus
from teleop_record import (
    compute_workbench_pick_place_waypoints,
    check_vial_jaw_contacts,
)
from workbench_vision import feedback_frames_mm

OFFSETS = (
    (0, 0),
    (-5, 0),
    (5, 0),
    (0, 10),
    (0, -10),
    (-3, 4),
    (4, -6),
    (-4, -6),
    (3, 5),
)


def station36():
    """Create an isolated workbench, leaving saved XML and calibration alone."""
    return Workbench(vision_plant(FOLDED), wrist_profile=FOLDED)


def hover_views(bench):
    """Co-sample three pinhole views at a ToF grid in frozen sim time."""
    cal = bench.cal
    camera = cal["hand"]["camera"]
    if not bench.plant.oblique_oh3 or any(
        np.any(d) for d in (cal["D_left"], cal["D_right"], camera["D"])
    ):
        raise ValueError("Expected undistorted oblique OH3 and folded H3")
    left = cal["base_from_left"]
    right = left @ np.linalg.inv(cal["right_from_left"])
    wrist = feedback_frames_mm(bench.plant.read_sensors())[0] @ camera["wrist_from_sensor"]
    def frame(name):
        if name == "wrist_cam" and bench.wrist_lens is not None:
            from h3_optics import Exposure
            return Exposure(bench, bench.wrist_lens).capture()
        return bench.cast(name)

    return [
        silhouette(*frame(name), k, pose, getattr(bench, "pick_xy", (-160., -240.)))
        for name, k, pose in (
            ("overhead_cam", cal["K_left"], left),
            ("overhead_right_cam", cal["K_right"], right),
            ("wrist_cam", camera["K"], wrist),
        )
    ]


def tracking_views(bench):
    """Fixed pick-area crops and every fourth H3 ray, sharing the live plant."""
    view = copy.copy(bench)
    view.rays = bench.rays.copy()
    view.cal = copy.deepcopy(bench.cal)
    view.visibility = {}
    for eye, name in (("left", "overhead_cam"), ("right", "overhead_right_cam")):
        view.rays[name] = bench.rays[name][160:340, 130:350]
        k = np.array(bench.cal["K_" + eye], float)
        k[:2, 2] -= [130, 160]
        view.cal["K_" + eye] = k
    view.rays["wrist_cam"] = bench.rays["wrist_cam"][::4, ::4]
    view.mirror_m = bench.mirror_m[::4, ::4]
    view.wrist_support = bench.wrist_support[::4, ::4]
    camera = view.cal["hand"]["camera"]
    camera["K"] = np.diag([0.25, 0.25, 1]) @ camera["K"]
    return view


def contact_step(m, d, subdivisions=1):
    """Hold the control command for one tick while integrating contact more finely."""
    if subdivisions == 1:
        mj.mj_step(m, d)
        return
    if subdivisions not in (2, 4):
        raise ValueError("Unsupported contact subdivision")
    dt = m.opt.timestep
    try:
        m.opt.timestep = dt / subdivisions
        mj.mj_step(m, d, nstep=subdivisions)
    finally:
        m.opt.timestep = dt


def trial(
    bench,
    dx,
    dy,
    *,
    guided=True,
    compensate=True,
    grids=3,
    multiview=False,
    track=False,
    trace=None,
    monitor=None,
    score_step=None,
    camera_hz=30,
    survey=None,
    resume=False,
    target_geom="vial_red_geom",
    contact_substeps=1,
):
    if camera_hz not in (30, 60, 120):
        raise ValueError("Expected 30, 60 or 120 Hz")
    if track and not multiview:
        raise ValueError("Tracking requires multiview guidance")
    if multiview and not guided:
        raise ValueError("Multiview guidance requires ranging")
    p = bench.plant
    m, d = p.model, p.data
    if grids not in (1, 3, 6, 9) or not np.isclose(m.opt.timestep, 0.002):
        raise ValueError("Expected 1, 3, 6 or 9 range grids at 500 Hz physics")
    hover_steps = max(100, round(grids / (15 * m.opt.timestep)))
    capture_steps = {
        hover_steps - round(i / (15 * m.opt.timestep)) for i in range(grids)
    }
    history = []
    next_sample = 1
    estimate = None
    wp = compute_workbench_pick_place_waypoints()
    seed = wp[2][0]
    checkpoints = {round(i / (15 * m.opt.timestep)) for i in range(1, 10)}
    previous = None
    corrections = []
    if resume:
        if dx or dy or survey is None or d.time <= 0 or not np.allclose(
                d.qpos[p._qpos_adr], np.radians(wp[1][0]), atol=.01):
            raise ValueError("Resume requires a settled return to survey pose")
    else:
        mj.mj_resetData(m, d)
        d.joint("vial_red_free").qpos[:2] += np.array([dx, dy]) / 1000
        d.qpos[p._qpos_adr] = np.radians(wp[1][0])
    target = np.r_[np.radians(wp[1][0]), 0]
    mj.mj_forward(m, d)
    if survey is not None:
        survey(bench, wp)
        seed = wp[2][0]
        target = np.r_[np.radians(wp[1][0]), 0]
        next_sample = round(d.time * camera_hz) + 1
    reference = getattr(bench, "pick_xy", (-160., -240.))
    for j, (k, steps) in enumerate(
        [(1, hover_steps), (2, 500), (2, 150), (3, 350), (3, 150), (4, 500), (4, 250)]
    ):
        if guided and j == 1:
            estimate = hover_fit(history, d.time, reference)
            if estimate is None:
                raise ValueError("No supported cylinder fit")
            if multiview:
                estimate = consensus(hover_views(bench), estimate)
                if estimate is None:
                    raise ValueError("Unsupported or conflicting hover observations")
            q = local_target(p, wp[2][0], estimate)
            if q is None:
                raise ValueError("No continuous local solution")
            wp[2] = (q, 40)
            wp[3] = (q, 16)
            if track:
                view = tracking_views(bench)
        start = target.copy()
        target = np.r_[np.radians(wp[k][0]), 0.0005 * (40 - wp[k][1])]
        initial = target.copy()
        for i in range(steps):
            if track and j == 1 and i in checkpoints:
                mj.mj_forward(m, d)
                tof = hover_fit([(d.time, observe(bench))], d.time, reference)
                xy = consensus(hover_views(view), tof)
                stable = (
                    xy is not None
                    and previous is not None
                    and np.linalg.norm(xy - previous) <= 0.5
                )
                if stable:
                    revised = (xy + previous) / 2
                    if np.linalg.norm(revised - estimate) > 0.25:
                        q = local_target(p, seed, revised)
                        if q is None:
                            raise ValueError("No continuous tracking solution")
                        # Blend each change with zero initial and final velocity.
                        # Refuse large corrections too late for a 200 ms blend.
                        if (
                            i > round(0.5 / m.opt.timestep)
                            and np.linalg.norm(revised - estimate) > 1
                        ):
                            raise ValueError("Late target shift before jaw entry")
                        corrections.append((i, np.radians(q) - target[:7]))
                        target[:7] = np.radians(q)
                        wp[2], wp[3] = (q, 40), (q, 16)
                        estimate = revised
                previous = xy
                if trace is not None:
                    trace.append((d.time, xy, estimate.copy(), stable))
                if i == max(checkpoints) and not stable:
                    raise ValueError("No stable multiview lock before jaw entry")
            u = (i + 1) / steps
            d.ctrl[:] = start + (initial - start) * (u * u * (3 - 2 * u))
            if track and j == 1:
                for begin, delta in corrections:
                    w = min(1.0, (i + 1 - begin) / 100)
                    d.ctrl[:7] += delta * w * w * (3 - 2 * w)
            if compensate:
                d.ctrl[:7] += d.qfrc_bias[p._dof_adr] / m.actuator_gainprm[:7, 0]
            if score_step is not None and j >= 5:
                score_step(d.time)
            contact_step(m, d, contact_substeps if j >= 3 else 1)
            if monitor is not None and round(d.time / m.opt.timestep) == round(
                next_sample / (camera_hz * m.opt.timestep)
            ):
                range_due = next_sample % (camera_hz // 15) == 0
                next_sample += 1
                if j >= 3 and (range_due or j >= 5):
                    if range_due:
                        mj.mj_forward(m, d)
                    monitor(
                        d.time,
                        "closing" if j == 3 else "baseline" if j == 4 else "lift",
                        range_due,
                    )
            if guided and j == 0 and i + 1 in capture_steps:
                mj.mj_forward(m, d)
                history.append((d.time, observe(bench)))
            if i % 25 == 24:
                mj.mj_forward(m, d)
                xyz = d.geom(target_geom).xpos * 1000
                gap = 40 - 1000 * (
                    d.joint("grip_left").qpos[0] + d.joint("grip_right").qpos[0]
                )
                contacts = {
                    g
                    for pair in check_vial_jaw_contacts(m, d, target_geom)
                    for g in pair
                    if g.startswith("jaw_")
                }
                yield (
                    j,
                    d.time,
                    xyz,
                    gap,
                    contacts,
                    d.site("tcp_site").xpos * 1000,
                    estimate,
                )


def wrist_points(bench):
    p = bench.plant
    sensor = (
        feedback_frames_mm(p.read_sensors())[0] @ bench.cal["range"]["wrist_from_sensor"]
    )
    data = bench.cast("hand_tof")
    return registered_grid(data, bench.rays["hand_tof"], sensor)


def registered_grid(data, rays, sensor):
    """Project one radial range exposure into base millimeters at its own pose."""
    use = ((data["status"] == 5) & (data["count"] == 1) & (data["sigma"] <= 2)
           & (data["mm"] > 0) & np.isfinite(data["mm"]))
    points = (
        sensor[:3, 3]
        + np.einsum("ij,nj->ni", sensor[:3, :3], rays[use])
        * data["mm"][use, None]
    )
    grid = np.full((*data.shape, 3), np.nan)
    grid[use] = points
    return grid


def observe(bench, *, height=50., grid=None):
    grid = wrist_points(bench) if grid is None else grid
    points = grid.reshape(-1, 3)
    xy = points[:, :2]
    side = (
        (points[:, 2] > 3)
        & (points[:, 2] < height-3)
        & (np.linalg.norm(xy - getattr(bench, "pick_xy", (-160., -240.)), axis=1) < 28)
    )
    return np.where(side[:, None], points, np.nan).reshape(grid.shape)


def hover_fit(history, now, reference=(-160., -240.)):
    """Average co-visible world points by zone only while hovering over a static target."""
    if not history:
        return
    times = np.array([t for t, _ in history])
    if (
        not np.isfinite(times).all()
        or not np.isfinite(now)
        or abs(times[-1] - now) > 1e-8
        or np.any(abs(np.diff(times) - 1 / 15) > 0.002)
    ):
        return
    points = np.asarray([grid for _, grid in history])
    if points.shape[1:] != (42, 54, 3):
        return
    common = np.isfinite(points).all(axis=(0, 3))
    if common.sum() < 20:
        return
    samples = points[:, common]
    # Reject coherent displacement or a changed optical viewpoint.
    shift = np.median(samples - samples[-1], axis=1)
    if np.max(np.linalg.norm(shift, axis=1)) > 1:
        return
    return fit(samples.mean(axis=0)[:, :2], reference)


def fit(side, reference=(-160., -240.)):
    if len(side) < 20 or not np.isfinite(side).all():
        return
    center = np.array(reference, float)
    for i in range(12):
        vec = center - side
        lengths = np.linalg.norm(vec, axis=1)
        jac = vec / np.maximum(lengths, 1e-6)[:, None]
        if np.linalg.cond(jac) > 8:
            return
        step = np.linalg.lstsq(jac, 14 - lengths, rcond=None)[0]
        center += step
        if np.linalg.norm(step) < 1e-6:
            break
    err = abs(np.linalg.norm(center - side, axis=1) - 14)
    if np.percentile(err, 95) > 0.6 or np.linalg.norm(center - reference) > 12:
        return
    return center


def local_target(p, seed, center):
    """Refine a nearby grasp without reseeding the global IK solver."""
    m = p.model
    scratch = mj.MjData(m)
    q = np.radians(seed)
    jac = np.empty((6, m.nv))
    target = np.r_[center, 40.0] / 1000
    for i in range(12):
        scratch.qpos[p._qpos_adr] = q
        mj.mj_forward(m, scratch)
        R = scratch.body("j7_tool").xmat.reshape(3, 3)
        if not i:
            orientation = R.copy()
        delta = target - scratch.site("tcp_site").xpos
        turn = np.cross(R.T, orientation.T).sum(axis=0) * 0.5
        if np.linalg.norm(delta) < 1e-6 and np.linalg.norm(turn) < 1e-5:
            if np.max(abs(q - np.radians(seed))) > np.radians(10):
                return
            return np.degrees(q)
        mj.mj_jacSite(m, scratch, jac[:3], jac[3:], m.site("tcp_site").id)
        q += np.linalg.lstsq(jac[:, p._dof_adr], np.r_[delta, turn], rcond=None)[0]
        if ((q < m.jnt_range[:7, 0]) | (q > m.jnt_range[:7, 1])).any():
            return


def disturbed(bench, acceleration, *, track, trace):
    """Apply a 50 ms horizontal push 22 mm below the free body's center.

    The scorer owns the disturbance. The estimator cannot read the force,
    object pose, or commanded displacement through its input interface.
    """
    m, d = bench.plant.model, bench.plant.data
    body = m.geom("vial_red_geom").bodyid[0]
    try:
        for row in trial(bench, 0, 0, multiview=True, track=track, trace=trace):
            force = (
                m.body_mass[body] * acceleration if abs(row[1] - 0.30) < 1e-8 else 0.0
            )
            d.xfrc_applied[body, 0] = force
            d.xfrc_applied[body, 4] = -0.022 * force
            yield row
    finally:
        d.xfrc_applied[body, [0, 4]] = 0.0


def disturbance_score(bench, acceleration, track):
    trace = []
    samples = list(disturbed(bench, acceleration, track=track, trace=trace))
    # Score against the settled position before the first possible jaw
    # contact, so knocking the vial toward the old target earns no credit.
    reference = next(row[2][:2] for row in samples if abs(row[1] - 0.75) < 1e-8)
    settled = [row for row in samples if row[0] == 2][-1]
    return dict(
        acceleration=acceleration,
        track=track,
        displacement_mm=(reference - samples[0][2][:2]).tolist(),
        aim_error_mm=float(np.linalg.norm(settled[6] - reference)),
        preclose_error_mm=float(np.linalg.norm(settled[5] - np.r_[reference, 40.0])),
        lift_mm=float(samples[-1][2][2] - samples[0][2][2]),
        bilateral_samples=sum(len(r[4]) == 2 for r in samples if r[0] >= 5),
        observations=len(trace),
        stable_pairs=sum(bool(v[3]) for v in trace),
    )


def retention_observation(view, monitor, t, image, mask, phase):
    """Register live ToF and the wrist image against the tool at acquisition."""
    p = view.plant
    camera = view.cal["hand"]["camera"]
    wrist, tcp = feedback_frames_mm(p.read_sensors())
    sensor = wrist @ view.cal["range"]["wrist_from_sensor"]
    optical = wrist @ camera["wrist_from_sensor"]
    cap = tcp[:3, 3] + [0, 0, 10]
    uv = camera["K"] @ optical[:3, :3].T @ (cap - optical[:3, 3])
    zones = view.cast("hand_tof")
    relative = (
        sensor[:3, 3]
        - tcp[:3, 3]
        + np.einsum("ij,hwj->hwi", sensor[:3, :3], view.rays["hand_tof"])
        * zones["mm"][..., None]
    )
    relative = monitor.registered(relative, tcp[:3, :3], phase)
    event = monitor.update(t, image, mask, uv[:2] / uv[2], zones, relative, phase)
    return event, zones


def retention_trial(
    bench,
    force,
    record=None,
    *,
    onset=3.55,
    optical_record=None,
    compare_rates=False,
    lens=None,
):
    """Monitor a tracked grasp. The external load and scoring stay outside the estimator."""
    from vial_retention import Retention

    if bench.wrist_lens is not None:
        if lens is not None and lens != bench.wrist_lens:
            raise ValueError("Conflicting wrist focus and retention lens")
        lens = bench.wrist_lens
    camera_hz = 120 if compare_rates else 30
    monitors = {hz: Retention(hz) for hz in ((30, 60, 120) if compare_rates else (30,))}
    monitor = monitors[30]
    view = tracking_views(bench)
    if compare_rates:
        # Offline folded image coordinates after mirror compensation.
        # Sample every fourth ray of a 640 x 480 crop, without resizing.
        roi = np.s_[40:160, 112:272]
        view.rays["wrist_cam"] = view.rays["wrist_cam"][roi]
        view.mirror_m = view.mirror_m[roi]
        view.wrist_support = view.wrist_support[roi]
        view.cal["hand"]["camera"]["K"][:2, 2] -= [112, 40]
    p = bench.plant
    camera = view.cal["hand"]["camera"]
    events = []
    motion = {hz: [] for hz in monitors}
    extra = copy.copy(view)
    extra.plant = copy.copy(p)
    extra.plant.data = mj.MjData(p.model)
    if not np.isfinite(onset) or not 2.5 <= onset <= 3.8:
        raise ValueError("Expected load during lift or hold")

    exposure = None
    if lens is not None:
        from h3_optics import Exposure

        exposure = Exposure(view, lens)

    def capture(t, phase, range_due):
        if exposure is not None:
            image, mask = exposure.capture()
        elif range_due:
            image, mask = view.cast("wrist_cam")
        else:
            # Use the actual pose without advancing the live solver or
            # refreshing the bias torque used by the next control step.
            extra.plant.data.qpos[:] = p.data.qpos
            mj.mj_fwdPosition(p.model, extra.plant.data)
            image, mask = extra.cast("wrist_cam")
        if phase == "lift":
            tick = round(t * camera_hz)
            for hz, observer in monitors.items():
                if tick % (camera_hz // hz) == 0:
                    optical = observer.optical_motion(t, image, mask)
                    motion[hz].append(optical)
            if optical_record is not None:
                optical_record(motion[camera_hz][-1], image)
        if not range_due:
            return
        event, zones = retention_observation(view, monitor, t, image, mask, phase)
        for hz, observer in monitors.items():
            if hz != 30:
                observer.reference = monitor.reference
                observer.last = monitor.last
                observer.lost = monitor.lost
        events.append(event)
        if record is not None:
            record(event, image, zones)

    body = p.model.geom("vial_red_geom").bodyid[0]
    released = None
    scoring = mj.MjData(p.model)
    separation = []
    continuous = []

    def score_step(t):
        # Recompute contacts at exactly this pose without disturbing integration.
        scoring.qpos[:] = p.data.qpos
        mj.mj_fwdPosition(p.model, scoring)
        if not check_vial_jaw_contacts(p.model, scoring):
            separation.append(t)
            if len(separation) >= 5 and t - separation[-5] < 0.009:
                continuous.append(separation[-5])
        p.data.xfrc_applied[body, 2] = (
            -force if onset - 1e-9 <= t < onset + 0.2 - 1e-9 else 0.0
        )

    try:
        for j, t, xyz, gap, touch, tcp, est in trial(
            bench,
            0,
            0,
            multiview=True,
            track=True,
            monitor=capture,
            score_step=score_step,
            camera_hz=camera_hz,
        ):
            if j >= 5 and not touch and released is None:
                released = t
    finally:
        p.data.xfrc_applied[body, 2] = 0
    return dict(
        hand_revision=bench.cal["hand"]["revision"],
        lens_trial=vars(lens) if lens else None,
        load_N=force,
        onset_s=onset,
        optical_motion=motion[30],
        optical_rates=motion if compare_rates else None,
        folded_crop_xywh=[448, 160, 640, 480] if compare_rates else None,
        first_contact_free_step_s=separation[0] if separation else None,
        first_five_free_steps_s=continuous[0] if continuous else None,
        events=events,
        first_contact_free_sample_s=released,
        final_relative_z_mm=float(xyz[2] - tcp[2]),
        final_contacts=len(touch),
    )


def score(bench, dx, dy, **options):
    samples = list(trial(bench, dx, dy, **options))
    _, _, _, _, contacts, tcp, estimate = [r for r in samples if r[0] == 4][-1]
    expected = np.array([-160 + dx, -240 + dy, 40])
    return dict(
        offset=[dx, dy],
        fit_error_mm=None
        if estimate is None
        else float(np.linalg.norm(estimate - expected[:2])),
        close_error_mm=float(np.linalg.norm(tcp - expected)),
        close_contacts=len(contacts),
        lift_mm=float(samples[-1][2][2] - samples[0][2][2]),
        bilateral_lift_samples=sum(len(r[4]) == 2 for r in samples if r[0] >= 5),
        lift_samples=sum(r[0] >= 5 for r in samples),
        max_gap_mm=float(max(r[3] for r in samples)),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--grids", type=int, choices=(1, 3, 6, 9), default=3)
    parser.add_argument(
        "--nominal",
        action="store_true",
        help="Compare with unchanged nominal grasp coordinates",
    )
    parser.add_argument(
        "--multiview",
        action="store_true",
        help="Require OH3, folded H3 and ToF agreement at hover",
    )
    parser.add_argument(
        "--push",
        type=float,
        choices=(-14.0, 0.0, 14.0),
        help="Compare fixed and tracked multiview grasps after a simulated push in m/s²",
    )
    parser.add_argument(
        "--retention",
        type=float,
        choices=(0.0, 0.15, 0.3, 0.5, 1.0),
        help="Monitor H3 through closure and lift with a simulated downward load in N",
    )
    parser.add_argument(
        "--compare-rates",
        action="store_true",
        help="Compare nested 30/60/120 Hz H3 observations on one simulated VGA crop",
    )
    parser.add_argument(
        "--lens",
        nargs=3,
        type=float,
        metavar=("FOCUS_MM", "F_NUMBER", "EXPOSURE_MS"),
        help="Finite aperture and motion during retention only",
    )
    parser.add_argument("--wrist-profile", choices=(*OBLIQUE_PROFILES, *CLOSE_FOCUS), default=None)
    args = parser.parse_args()
    if args.wrist_profile and not (args.multiview or args.push is not None or args.retention is not None):
        parser.error("--wrist-profile requires --multiview, --push or --retention")
    profile = args.wrist_profile or OBLIQUE
    lens = None
    if args.lens and profile in CLOSE_FOCUS:
        parser.error("The close-focus profile already specifies the lens")
    if args.lens:
        from h3_optics import Lens

        if args.retention is None or not args.compare_rates:
            parser.error("--lens requires --retention and --compare-rates")
        lens = Lens(*args.lens)
    if args.compare_rates and args.retention is None:
        parser.error("--compare-rates requires --retention")
    if args.retention is not None:
        if args.push is not None or args.nominal or args.multiview or args.grids != 3:
            parser.error("--retention runs its own tracked three-grid benchmark")
        bench = Workbench(vision_plant(profile), wrist_profile=profile)
        print(
            json.dumps(
                retention_trial(
                    bench, args.retention, compare_rates=args.compare_rates, lens=lens
                ),
                allow_nan=False,
            )
        )
        raise SystemExit
    if args.push is not None:
        if args.nominal or args.multiview or args.grids != 3:
            parser.error("--push runs its own paired three-grid benchmark")
        bench = Workbench(vision_plant(profile), wrist_profile=profile)
        for track in (False, True):
            print(
                json.dumps(disturbance_score(bench, args.push, track), allow_nan=False),
                flush=True,
            )
        raise SystemExit
    if args.multiview and args.nominal:
        parser.error("Choose either nominal or multiview")
    bench = (
        Workbench(vision_plant(profile), wrist_profile=profile)
        if args.multiview
        else station36()
    )
    for dx, dy in OFFSETS:
        print(
            json.dumps(
                score(
                    bench,
                    dx,
                    dy,
                    guided=not args.nominal,
                    grids=args.grids,
                    multiview=args.multiview,
                ),
                allow_nan=False,
            )
        )
