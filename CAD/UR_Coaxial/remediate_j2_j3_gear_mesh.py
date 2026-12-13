"""Inspect and remediate planetary gear mesh overlaps in J2 (36:1) and J3/Elbow (24:1).

Modes:
- "inspect": Read-only B-Rep interference & geometry audit of all J2 (36:1) and J3 (24:1)
  planetary gear bodies.
- "apply": Apply reviewed clocking and/or FDM backlash clearance fixes to J2 & J3 gears,
  then re-run interference check on the same gear sets.
"""
import math
import adsk.core
import adsk.fusion


def _collect_gear_proxies(root, tag):
    """Return list of (occ, body_proxy, body_name, occ_name) for visible solid bodies matching tag."""
    found = []
    for occ in root.allOccurrences:
        if not occ.isLightBulbOn:
            continue
        comp = occ.component
        for b in comp.bRepBodies:
            if not b.isVisible or not b.isSolid:
                continue
            if tag in b.name:
                proxy = b.createForAssemblyContext(occ)
                found.append((occ, proxy, b.name, occ.name))
    return found


def _analyze_group(design, proxies):
    """Run native B-Rep interference analysis on a list of (occ, proxy, body_name, occ_name)."""
    if len(proxies) < 2:
        return []
    col = adsk.core.ObjectCollection.create()
    name_by_token = {}
    for occ, proxy, bname, oname in proxies:
        col.add(proxy)
        name_by_token[proxy.entityToken] = f"{oname}::{bname}"
    inp = design.createInterferenceInput(col)
    inp.areCoincidentFacesIncluded = False
    results = design.analyzeInterference(inp)
    out = []
    for i in range(results.count):
        res = results.item(i)
        e1 = res.entityOne
        e2 = res.entityTwo
        n1 = name_by_token.get(e1.entityToken, getattr(e1, "name", "?"))
        n2 = name_by_token.get(e2.entityToken, getattr(e2, "name", "?"))
        ib = res.interferenceBody
        vol_mm3 = round(ib.volume * 1000.0, 3) if ib else 0.0
        bb = ib.boundingBox if ib else None
        if bb:
            dx = round((bb.maxPoint.x - bb.minPoint.x) * 10.0, 3)
            dy = round((bb.maxPoint.y - bb.minPoint.y) * 10.0, 3)
            dz = round((bb.maxPoint.z - bb.minPoint.z) * 10.0, 3)
            cx = round(0.5 * (bb.minPoint.x + bb.maxPoint.x) * 10.0, 2)
            cy = round(0.5 * (bb.minPoint.y + bb.maxPoint.y) * 10.0, 2)
            cz = round(0.5 * (bb.minPoint.z + bb.maxPoint.z) * 10.0, 2)
            size_mm = [dx, dy, dz]
            center_mm = [cx, cy, cz]
        else:
            size_mm = None
            center_mm = None
        out.append({
            "one": n1,
            "two": n2,
            "vol_mm3": vol_mm3,
            "size_mm": size_mm,
            "center_mm": center_mm,
        })
    out.sort(key=lambda x: -x["vol_mm3"])
    return out


def _describe_group(proxies):
    info = []
    for occ, proxy, bname, oname in proxies:
        bb = proxy.boundingBox
        cx = round(0.5 * (bb.minPoint.x + bb.maxPoint.x) * 10.0, 2)
        cy = round(0.5 * (bb.minPoint.y + bb.maxPoint.y) * 10.0, 2)
        cz = round(0.5 * (bb.minPoint.z + bb.maxPoint.z) * 10.0, 2)
        dx = round((bb.maxPoint.x - bb.minPoint.x) * 10.0, 2)
        dy = round((bb.maxPoint.y - bb.minPoint.y) * 10.0, 2)
        dz = round((bb.maxPoint.z - bb.minPoint.z) * 10.0, 2)
        info.append({
            "occ": oname,
            "body": bname,
            "center_mm": [cx, cy, cz],
            "size_mm": [dx, dy, dz],
            "faces": proxy.faces.count,
        })
    return info


def _pair_vol_mm3(design, proxy_a, proxy_b):
    col = adsk.core.ObjectCollection.create()
    col.add(proxy_a)
    col.add(proxy_b)
    inp = design.createInterferenceInput(col)
    inp.areCoincidentFacesIncluded = False
    results = design.analyzeInterference(inp)
    total = 0.0
    for i in range(results.count):
        ib = results.item(i).interferenceBody
        if ib:
            total += ib.volume * 1000.0
    return round(total, 3)


def _sweep_clocking(design, occ_move, body_move_name, proxy_fixed, axis_vec, angles_deg):
    """Temporarily rotate occ_move around its bounding-box center along axis_vec,
    measure interference with proxy_fixed at each angle, and restore original transform."""
    orig = occ_move.transform2.copy()
    bb = occ_move.boundingBox
    center = adsk.core.Point3D.create(
        0.5 * (bb.minPoint.x + bb.maxPoint.x),
        0.5 * (bb.minPoint.y + bb.maxPoint.y),
        0.5 * (bb.minPoint.z + bb.maxPoint.z),
    )
    b_move = next(b for b in occ_move.component.bRepBodies if b.name == body_move_name)
    samples = []
    try:
        for deg in angles_deg:
            rot = adsk.core.Matrix3D.create()
            rot.setToRotation(math.radians(deg), axis_vec, center)
            m = orig.copy()
            m.transformBy(rot)
            occ_move.transform2 = m
            proxy_m = b_move.createForAssemblyContext(occ_move)
            vol = _pair_vol_mm3(design, proxy_m, proxy_fixed)
            samples.append({"deg": deg, "vol_mm3": vol})
    finally:
        occ_move.transform2 = orig
    best = min(samples, key=lambda s: s["vol_mm3"])
    return {"best": best, "samples": samples}


def _rotate_body_y(comp, body_name, deg, feat_name):
    """Rotate a single gear body inside its own component around its local Y-axis center."""
    body = next((b for b in comp.bRepBodies if b.name == body_name and b.isVisible), None)
    if not body:
        return {"status": "missing_body"}
    bb = body.boundingBox
    center = adsk.core.Point3D.create(
        0.5 * (bb.minPoint.x + bb.maxPoint.x),
        0.5 * (bb.minPoint.y + bb.maxPoint.y),
        0.5 * (bb.minPoint.z + bb.maxPoint.z),
    )
    rot = adsk.core.Matrix3D.create()
    rot.setToRotation(math.radians(deg), adsk.core.Vector3D.create(0.0, 1.0, 0.0), center)
    col = adsk.core.ObjectCollection.create()
    col.add(body)
    mi = comp.features.moveFeatures.createInput2(col)
    mi.defineAsFreeMove(rot)
    mf = comp.features.moveFeatures.add(mi)
    mf.name = feat_name
    return {"status": "ok", "deg": deg, "health": mf.healthState}


def _offset_gear_teeth(comp, body_name, offset_cm, name):
    """Offset outer tooth faces of a Y-axis gear body by offset_cm (negative = thin teeth for FDM backlash),
    preserving top/bottom planar faces and inner bore faces."""
    body = next((b for b in comp.bRepBodies if b.name == body_name and b.isVisible), None)
    if not body:
        return {"status": "missing_body"}
    bb = body.boundingBox
    cx = 0.5 * (bb.minPoint.x + bb.maxPoint.x)
    cz = 0.5 * (bb.minPoint.z + bb.maxPoint.z)
    r_max = 0.5 * max(bb.maxPoint.x - bb.minPoint.x, bb.maxPoint.z - bb.minPoint.z)
    r_cutoff = 0.65 * r_max  # strictly outside bore, strictly on tooth tips/flanks/roots

    faces = []
    for f in body.faces:
        geom = f.geometry
        if geom.surfaceType == adsk.core.SurfaceTypes.PlaneSurfaceType:
            ny = abs(geom.normal.y)
            if ny > 0.9:
                continue
        pt = f.pointOnFace
        r = math.hypot(pt.x - cx, pt.z - cz)
        if r >= r_cutoff:
            faces.append(f)

    if not faces:
        return {"status": "no_tooth_faces"}

    try:
        ofi = comp.features.offsetFacesFeatures.createInput(
            faces, adsk.core.ValueInput.createByReal(offset_cm)
        )
        of = comp.features.offsetFacesFeatures.add(ofi)
        of.name = name
        return {"status": "ok", "faces_offset": len(faces), "health": of.healthState}
    except Exception as exc:
        return {"status": "error", "faces_tried": len(faces), "error": str(exc)}


def remediate_j2_j3_gear_mesh(design, mode="inspect", params=None):
    params = params or {}
    root = design.rootComponent

    j2_proxies = _collect_gear_proxies(root, "36to1")
    j3_proxies = _collect_gear_proxies(root, "24to1")

    if mode == "inspect":
        return {
            "mode": "inspect",
            "j2_count": len(j2_proxies),
            "j3_count": len(j3_proxies),
            "j2_gears": _describe_group(j2_proxies),
            "j3_gears": _describe_group(j3_proxies),
            "j2_interferences": _analyze_group(design, j2_proxies),
            "j3_interferences": _analyze_group(design, j3_proxies),
        }

    if mode == "diagnose":
        by_body = {bname: (occ, proxy, bname, oname) for occ, proxy, bname, oname in j2_proxies + j3_proxies}
        y_axis = adsk.core.Vector3D.create(0.0, 1.0, 0.0)
        report = {"mode": "diagnose", "sweeps": {}}

        p1_occ, _, p1_b, _ = by_body["J3_S2_20T_Planet_1_24to1"]
        _, s2_sun_p, _, _ = by_body["J3_S1_Carrier_S2_20T_Sun_24to1"]
        report["sweeps"]["J3_S2_Planet_1_vs_Sun"] = _sweep_clocking(
            design, p1_occ, p1_b, s2_sun_p, y_axis, [0, 3, 6, 9, 12, 15, -3, -6, -9]
        )

        s1_occ, _, s1_b, _ = by_body["J3_S1_12T_Sun_24to1"]
        _, j3_p1_p, _, _ = by_body["J3_S1_24T_Planet_1_24to1"]
        report["sweeps"]["J3_S1_Sun_vs_Planet_1"] = _sweep_clocking(
            design, s1_occ, s1_b, j3_p1_p, y_axis, [0, 5, 10, 15, 20, -5, -10]
        )

        j2_s1_occ, _, j2_s1_b, _ = by_body["J2_S1_12T_Sun_36to1"]
        _, j2_p1_p, _, _ = by_body["J2_S1_24T_Planet_1_36to1"]
        report["sweeps"]["J2_S1_Sun_vs_Planet_1"] = _sweep_clocking(
            design, j2_s1_occ, j2_s1_b, j2_p1_p, y_axis, [0, 5, 10, 15, 20, -5, -10]
        )

        j2_p1_occ, _, j2_p1_b, _ = by_body["J2_S1_24T_Planet_1_36to1"]
        _, j2_ring_p, _, _ = by_body["J2_Ring_Barrel_60T_36to1"]
        report["sweeps"]["J2_S1_Planet_1_vs_Ring"] = _sweep_clocking(
            design, j2_p1_occ, j2_p1_b, j2_ring_p, y_axis, [0, 2.5, 5, 7.5, 10, -2.5, -5]
        )

        return report

    if mode == "apply":
        offset_mm = float(params.get("offset_mm", -0.15))
        offset_cm = offset_mm / 10.0
        by_body = {bname: (occ, proxy, bname, oname) for occ, proxy, bname, oname in j2_proxies + j3_proxies}
        report = {"mode": "apply", "offset_mm": offset_mm, "clocked": {}, "tooth_offsets": {}}

        # 1. Clocking fixes via component-local moveFeatures (immune to joint snapback)
        # Note: J3_S1_12T_Sun_24to1 was already clocked +5 deg in the previous apply call.
        clock_plan = [
            ("J3_S2_20T_Planet_1_24to1", 9.0),
            ("J3_S2_20T_Planet_2_24to1", -3.0),
            ("J3_S2_20T_Planet_3_24to1", 3.0),
            ("J2_S1_12T_Sun_36to1", 5.0),
            ("J2_S1_Carrier_S2_12T_Sun_36to1", 5.0),
        ]
        for bname, deg in clock_plan:
            if bname in by_body:
                occ = by_body[bname][0]
                report["clocked"][bname] = _rotate_body_y(
                    occ.component, bname, deg, f"{bname}_Clock_Fix"
                )

        # 2. Apply FDM backlash tooth thinning (-0.15 mm) on J2 & J3 planet gears
        planet_bodies = [
            "J2_S1_24T_Planet_1_36to1",
            "J2_S1_24T_Planet_2_36to1",
            "J2_S1_24T_Planet_3_36to1",
            "J2_S2_24T_Planet_1_36to1",
            "J2_S2_24T_Planet_2_36to1",
            "J2_S2_24T_Planet_3_36to1",
            "J3_S1_24T_Planet_1_24to1",
            "J3_S1_24T_Planet_2_24to1",
            "J3_S1_24T_Planet_3_24to1",
            "J3_S2_20T_Planet_1_24to1",
            "J3_S2_20T_Planet_2_24to1",
            "J3_S2_20T_Planet_3_24to1",
        ]
        seen_comps = set()
        for bname in planet_bodies:
            if bname not in by_body:
                continue
            occ = by_body[bname][0]
            comp = occ.component
            if comp.entityToken in seen_comps:
                report["tooth_offsets"][bname] = {"status": "shared_component_already_offset"}
                continue
            seen_comps.add(comp.entityToken)
            report["tooth_offsets"][bname] = _offset_gear_teeth(
                comp, bname, offset_cm, f"{bname}_FDM_Backlash"
            )

        # 3. Re-collect and verify interferences after fixes
        j2_after = _collect_gear_proxies(root, "36to1")
        j3_after = _collect_gear_proxies(root, "24to1")
        report["j2_interferences_after"] = _analyze_group(design, j2_after)
        report["j3_interferences_after"] = _analyze_group(design, j3_after)
        return report

    if mode == "finish":
        by_body = {bname: (occ, proxy, bname, oname) for occ, proxy, bname, oname in j2_proxies + j3_proxies}
        report = {"mode": "finish", "clocked": {}, "tooth_offsets": {}}

        # 1. Undo +5 deg on J2_S1_Carrier_S2_12T_Sun_36to1 so S1 carrier pins re-align with S1 planet bores
        if "J2_S1_Carrier_S2_12T_Sun_36to1" in by_body:
            occ = by_body["J2_S1_Carrier_S2_12T_Sun_36to1"][0]
            report["clocked"]["J2_S1_Carrier_S2_12T_Sun_36to1"] = _rotate_body_y(
                occ.component, "J2_S1_Carrier_S2_12T_Sun_36to1", -5.0, "J2_S1_Carrier_Restore_Pins"
            )

        # 2. Fix J3_S2_20T_Planet_3_24to1 (-6 deg to move from +3 to -3 deg, matching Planet 2)
        if "J3_S2_20T_Planet_3_24to1" in by_body:
            occ = by_body["J3_S2_20T_Planet_3_24to1"][0]
            report["clocked"]["J3_S2_20T_Planet_3_24to1"] = _rotate_body_y(
                occ.component, "J3_S2_20T_Planet_3_24to1", -6.0, "J3_S2_Planet_3_Clock_Fix2"
            )

        # 3. Additional -0.05 mm on J2 S1/S2 planets and J3 S1 planets (total -0.20 mm FDM backlash)
        extra_planets = [
            "J2_S1_24T_Planet_1_36to1",
            "J2_S1_24T_Planet_2_36to1",
            "J2_S1_24T_Planet_3_36to1",
            "J2_S2_24T_Planet_1_36to1",
            "J2_S2_24T_Planet_2_36to1",
            "J2_S2_24T_Planet_3_36to1",
            "J3_S1_24T_Planet_1_24to1",
            "J3_S1_24T_Planet_2_24to1",
            "J3_S1_24T_Planet_3_24to1",
        ]
        for bname in extra_planets:
            if bname in by_body:
                occ = by_body[bname][0]
                report["tooth_offsets"][bname] = _offset_gear_teeth(
                    occ.component, bname, -0.005, f"{bname}_FDM_Backlash_020"
                )

        # 4. -0.10 mm on J3_S1_12T_Sun_24to1 teeth
        if "J3_S1_12T_Sun_24to1" in by_body:
            occ = by_body["J3_S1_12T_Sun_24to1"][0]
            report["tooth_offsets"]["J3_S1_12T_Sun_24to1"] = _offset_gear_teeth(
                occ.component, "J3_S1_12T_Sun_24to1", -0.010, "J3_S1_Sun_FDM_Backlash"
            )

        j2_after = _collect_gear_proxies(root, "36to1")
        j3_after = _collect_gear_proxies(root, "24to1")
        report["j2_interferences_after"] = _analyze_group(design, j2_after)
        report["j3_interferences_after"] = _analyze_group(design, j3_after)
        return report

    raise ValueError(f"Unsupported mode: {mode}")
