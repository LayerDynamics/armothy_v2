"""Offline wrist retention for vials, boxes and hexagonal prisms."""

import cv2
import numpy as np

HEX_NORMALS = np.array([[1., 0.], [.5, np.sqrt(.75)], [-.5, np.sqrt(.75)]])


class Retention:
    """One instance per grasp. No contact or simulator object labels."""

    def __init__(self, camera_hz=30, *, interior_px=3):
        if camera_hz not in (30, 60, 120):
            raise ValueError("Expected 30, 60 or 120 Hz")
        self.period = 1 / camera_hz
        if interior_px not in (3, 11):
            raise ValueError('Unsupported wrist interior filter')
        self.interior = np.ones((interior_px, interior_px), np.uint8)
        self.last = None
        self.reference = []
        self.failures = 0
        self.lost = False
        self.camera_time = None
        self.edge = None

    def set_box(self, size, height, yaw):
        """Express tool-relative observations in the surveyed grasp frame."""
        if self.last is not None:
            raise ValueError("Cannot change geometry during a grasp")
        w, d = size
        if not (22 <= w <= 30 and w+3 <= d <= 36 and 39 <= height <= 61 and np.isfinite(yaw)):
            raise ValueError("Unsupported grasp geometry")
        self._prism(np.eye(2), np.array([w, d])/2, height, yaw)

    def set_hexagon(self, yaw):
        if self.last is not None or not np.isfinite(yaw):
            raise ValueError("Invalid prism orientation or active grasp")
        self._prism(HEX_NORMALS, np.full(3, 14.), 50., yaw)

    def _prism(self, normals, half, height, yaw):
        c, s = np.cos(yaw), np.sin(yaw)
        self.grasp_axes = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        self.normals = normals
        self.half = half
        self.depth = height-10
        self.start_rotation = None

    def registered(self, relative, rotation, phase):
        if not hasattr(self, 'grasp_axes'):
            return relative
        if self.start_rotation is None:
            if phase != 'baseline':
                return np.full_like(relative, np.nan)
            self.start_rotation = rotation.copy()
        return relative @ rotation @ self.start_rotation.T @ self.grasp_axes

    def optical_motion(self, t, image, mask):
        """Camera-only warning in sampled pixels. Never increments the loss votes."""
        if not np.isfinite(t) or (
            self.camera_time is not None and t <= self.camera_time
        ):
            raise ValueError("Out-of-order camera observation")
        dt = None if self.camera_time is None else t - self.camera_time
        self.camera_time = t
        previous, self.edge = self.edge, None
        result = dict(time_s=t, shift_px=None, speed_px_s=None, warning=None)
        if (
            len(self.reference) != 3
            or self.lost
            or self.last is None
            or not 0 <= t - self.last <= 0.070
        ):
            return result
        _, _, _, outlines, tones = zip(*self.reference)
        template = np.logical_and.reduce(outlines)
        if template.sum() < 2500 or np.ptp(tones) > 6:
            return result
        # On the folded H3 the right edge is clipped by the mirror.
        # Only use rows with visible foreground and exterior at the left edge.
        valid = (~mask) & (image > 0) & (image < 255)
        similar = valid & (abs(image.astype(float) - np.median(tones)) <= 6)
        clean = cv2.morphologyEx(
            similar.astype("uint8"), cv2.MORPH_OPEN, np.ones((3, 3), "uint8")
        )
        _, labels = cv2.connectedComponents(clean)
        counts = np.bincount(labels[template])
        if len(counts) < 2 or counts[1:].max() < 0.30 * template.sum():
            return result
        current = labels == (1 + np.argmax(counts[1:]))
        x = current.argmax(axis=1)
        ref = template.argmax(axis=1)
        rows = (template.sum(axis=1) >= 24) & (current.sum(axis=1) >= 12) & (x >= 2)
        rows &= valid[np.arange(len(x)), x - 1] & valid[np.arange(len(x)), x - 2]
        if rows.sum() < 30:
            return result
        shift = (x - ref).astype(float)
        self.edge = (rows, shift)
        result["shift_px"] = float(np.median(shift[rows]))
        # Exposures are rounded to 2 ms physics steps. A dropped frame
        # cannot provide consecutive-frame velocity at any of these rates.
        if previous is not None and abs(dt - self.period) <= 0.002001:
            common = rows & previous[0]
            if common.sum() >= 30:
                rate = float(np.median((shift - previous[1])[common]) / dt)
                result.update(
                    speed_px_s=rate, warning=result["shift_px"] >= 2 and rate >= 45
                )
        return result

    def update(self, t, image, mask, pixel, zones, relative, phase):
        if not np.isfinite(t) or (self.last is not None and t <= self.last):
            raise ValueError("Out-of-order wrist observation")
        gap = self.last is not None and t - self.last > 0.070
        self.last = t
        if gap:
            self.reference.clear()
        valid = (
            (zones["status"] == 5)
            & (zones["count"] == 1)
            & (zones["sigma"] <= 2)
            & (zones["mm"] >= 50)
            & np.isfinite(relative).all(axis=2)
        )
        inside = (
            valid
            & (np.linalg.norm(relative[:, :, :2], axis=2) < 15.5)
            & (relative[:, :, 2] > -36)
            & (relative[:, :, 2] < 0)
        )
        if hasattr(self, 'grasp_axes'):
            # Side returns within the measured outline plus 1 mm fit tolerance.
            # Exclude the support plane and the top face.
            inside = (valid & (np.abs(relative[..., :2] @ self.normals.T) <= self.half+1).all(axis=2)
                      & (relative[..., 2] > -self.depth+3) & (relative[..., 2] < 0))
        x, y = np.rint(pixel).astype(int)
        area = None
        if (
            3 <= x < image.shape[1] - 3
            and 3 <= y < image.shape[0] - 3
            and not mask[y - 3 : y + 4, x - 3 : x + 4].any()
        ):
            patch = image[y - 3 : y + 4, x - 3 : x + 4]
            tone = np.median(patch)
            if 6 < tone < 249:
                # Suppress isolated sensor noise before the large interior
                # opening. Never reconnect through a masked pixel.
                filtered = cv2.medianBlur(image, 3)
                corrected = filtered.astype(float)
                if phase == 'lift' and len(self.reference) == 3:
                    common = np.logical_and.reduce([r[1] for r in self.reference])
                    template = np.logical_and.reduce([r[3] for r in self.reference])
                    support = template & ~mask & (abs(corrected-tone) <= 18)
                    if ((inside & common).sum() >= .90*common.sum()
                            and support.sum() >= .80*template.sum()):
                        # A moving soft shadow has a spatial slope even
                        # when the held silhouette and range are unchanged.
                        v, u = np.nonzero(support)
                        design = np.column_stack([u-x, v-y, np.ones(len(u))])
                        dx,dy,_ = np.linalg.lstsq(design, corrected[support], rcond=None)[0]
                        # Model smooth, nonplanar glare only on supported pixels.
                        # Use normalized convolution so the background cannot
                        # darken edge samples. Never fill masked or missing data.
                        weight = cv2.GaussianBlur(support.astype(float), (0,0), 4)
                        light = cv2.GaussianBlur(corrected*support, (0,0), 4)
                        local = light / np.maximum(weight, 1e-6)
                        if np.hypot(dx,dy) <= .3 and abs(local[y,x]-tone) <= 4:
                            correction = np.clip(local - tone, -16, 16)
                            corrected -= np.where(weight >= .25, correction, 0.)
                # Segment a smooth interior, then restore the one-pixel
                # boundary lost to the gradient. Open before expansion so a
                # thin path of similar tones cannot bridge onto the table.
                kernel = np.ones((3, 3), np.uint8)
                valid_pixel = (~mask & (filtered > 0) & (filtered < 255)
                               & (abs(filtered.astype(float) - tone) <= 36))
                gradient = cv2.morphologyEx(filtered, cv2.MORPH_GRADIENT, kernel)
                def component(limit):
                    smooth = ((gradient <= limit) & valid_pixel).astype(np.uint8)
                    core = cv2.morphologyEx(smooth, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
                    _, regions = cv2.connectedComponents(core)
                    seed = regions[y, x]
                    selected = ((regions == seed) & (regions > 0)).astype(np.uint8)
                    similar = cv2.dilate(selected, kernel) & valid_pixel.astype(np.uint8)
                    clean = cv2.morphologyEx(similar, cv2.MORPH_OPEN, self.interior)
                    _, labels, stats, _ = cv2.connectedComponentsWithStats(clean)
                    label = labels[y, x]
                    size = int(stats[label, 4]) if label and stats[label, 4] >= 100 else None
                    return labels, label, size

                labels, label, area = component(5)
                if (phase == 'lift' and len(self.reference) == 3 and area
                        and area > 1.05*template.sum() and np.any(template & valid_pixel)):
                    # A weak edge can connect the part to the tray. Split
                    # only with independent depth and full silhouette support.
                    # Estimate diffuse intensity from the lower quartile to
                    # limit highlight bias. Re-segment without dark bridges.
                    diffuse = np.percentile(filtered[template & valid_pixel], 25)
                    valid_pixel &= filtered >= diffuse - 5
                    split, idx, count = component(5)
                    if count and (inside & common).sum() >= .90*common.sum():
                        depth = np.median([r[2] for r in self.reference], axis=0)
                        shared = inside & common
                        change = abs(zones["mm"][shared].astype(float) - depth[shared])
                        region = split == idx
                        iou = (template & region).sum() / (template | region).sum()
                        if iou >= .94 and len(change) >= 30 and np.percentile(change,95) <= 2:
                            labels, label, area = split, idx, count
        state = "unknown"
        partial_outline = False
        ratio = delta = None
        if phase == "closing":
            state = "closing"
        elif phase == "baseline":
            if area is not None and 3000 <= area <= 7500 and inside.sum() >= 40:
                self.reference.append(
                    (area, inside, zones["mm"].copy(), labels == label, tone)
                )
                self.reference = self.reference[-3:]
                state = "baseline"
            else:
                self.reference.clear()
        elif phase == "lift" and len(self.reference) == 3:
            areas, masks, ranges, outlines, tones = zip(*self.reference)
            # Track the original contact region even when the center pixel
            # now sees background. Exclude masked and saturated pixels.
            template = np.logical_and.reduce(outlines)
            visible = template & ~mask & (image > 0) & (image < 255)
            optical_ok = (
                template.sum() >= 0.85 * min(areas)
                and visible.sum() >= max(1500, 0.40 * template.sum())
                and np.ptp(image[~mask]) >= 12
            )
            common = np.logical_and.reduce(masks)
            usable = common & valid
            if (
                optical_ok
                and usable.sum() >= max(30, 0.55 * common.sum())
                and max(areas) <= 1.08 * min(areas)
            ):
                reference_tone = np.median(tones)
                observed = corrected[visible] if area is not None else image[visible].astype(float)
                # Compensate bounded common-mode illumination drift only
                # with independent range support. Keep the residual test.
                shift = 0.
                if area is not None and (inside & common).sum() >= .90*common.sum():
                    # A cast shadow can change brightness across the whole
                    # object. Require matching boundaries AND stable ranges
                    # before compensating a larger common illumination change.
                    current = labels == label
                    overlap = (template & current).sum() / (template | current).sum()
                    residual = abs(zones["mm"][usable].astype(float)
                                   - np.median(ranges, axis=0)[usable])
                    stable = (overlap >= .90 and usable.sum() >= .90*common.sum()
                              and np.percentile(residual, 95) <= 2)
                    bound = (.4 if stable else .22)*reference_tone
                    shift = np.clip(np.median(observed)-reference_tone,
                                    -bound, bound)
                ratio = float(np.mean(abs(observed-reference_tone-shift) <= 6))
                delta = float(
                    np.median(zones["mm"][usable] - np.median(ranges, axis=0)[usable])
                )
                # A second same-tone object can join the held object's
                # outline. Only tolerate outward growth when both independent
                # depth support and most of the original contour persist.
                if self.interior.shape[0] == 11 and area is not None and area > 1.05*np.median(areas):
                    current = labels == label
                    rows = (template.sum(axis=1) >= 12)
                    ends = lambda region: np.column_stack((
                        region.argmax(axis=1), region[:, ::-1].argmax(axis=1)))
                    sides = abs(ends(current)-ends(template)) <= 2
                    steady = sides.all(axis=1)
                    supported = rows.sum() >= 40 and steady[rows].mean() >= .65
                    if not supported and hasattr(self, 'normals') and len(self.normals) == 2:
                        # A same-tone neighbor can join one side of a rectangular
                        # part. Check independent top and bottom boundaries as
                        # well as the unobstructed side and measured 3D support.
                        columns = template.sum(axis=0) >= 12
                        vertical = (abs(ends(current.T)-ends(template.T)) <= 2).all(axis=1)
                        supported = (rows.sum() >= 40 and columns.sum() >= 40
                                     and steady[rows].mean() >= .5
                                     and sides[rows].mean(axis=0).max() >= .95
                                     and vertical[columns].mean() >= .9
                                     and (inside & common).sum() >= .90*common.sum())
                    depth_error = abs(zones["mm"][usable].astype(float)-np.median(ranges, axis=0)[usable])
                    partial_outline = bool(supported
                        and area <= 1.3*np.median(areas) and ratio >= .98
                        and usable.sum() >= .90*common.sum()
                        and np.percentile(depth_error, 95) <= 2)
                if ratio < 0.70 and delta > 10 and inside.sum() < 0.35 * common.sum():
                    state = "loss_candidate"
                elif (
                    area is None
                    or (abs(area / np.median(areas) - 1) > 0.05 and not partial_outline)
                    or ratio < 0.90
                    or abs(delta) > 3
                    or inside.sum() < 0.65 * common.sum()
                ):
                    state = "changed"
                elif visible.sum() >= 0.85 * template.sum():
                    state = "consistent"
        self.failures = self.failures + 1 if state == "loss_candidate" else 0
        self.lost |= self.failures >= 2
        return dict(
            time_s=t,
            state="lost" if self.lost else state,
            area_px=area,
            partial_outline=partial_outline,
            template_fraction=ratio,
            range_delta_mm=delta,
            near_zones=int(inside.sum()),
        )
