"""Route retracted travel across the Z-up roof of a slice's convex hull."""

import numpy as np
from scipy.spatial import ConvexHull, QhullError


_TOLERANCE = 1e-11


def _clip_segment(offset, slope):
    """Clip 0 <= t <= 1 to one or more arrays of half-spaces offset+t*slope >= 0."""
    moving = np.abs(slope) > _TOLERANCE
    bound = np.divide(-offset, slope, out=np.zeros_like(offset), where=moving)
    low = np.maximum(0, np.where(moving & (slope > 0), bound, -np.inf).max(axis=-1))
    high = np.minimum(1, np.where(moving & (slope < 0), bound, np.inf).min(axis=-1))
    hit = np.all(moving | (offset >= -_TOLERANCE), axis=-1) & (low <= high + _TOLERANCE)
    # A line touching a vertex can produce a numerically reversed interval.
    low, high = np.clip(np.minimum(low, high), 0, 1), np.clip(np.maximum(low, high), 0, 1)
    return low, high, hit


class TravelClearance:
    """Cache the upper hull facets of one isosurface for all of its travel moves."""

    def __init__(self, positions):
        points = np.asarray(positions, dtype=float).reshape(-1, 3)
        if not np.isfinite(points).all():
            raise ValueError('空走避障需要有限的等值面坐标。')
        self._max_z = float(points[:, 2].max()) if len(points) else None
        self._facets = None
        self._plane = None
        if not len(points):
            return

        low, high = points.min(axis=0), points.max(axis=0)
        self._scale = np.where(high > low, high - low, 1.0)
        self._origin = low
        normalized = (points - low) / self._scale
        if high[2] == low[2]:
            self._set_planar_roof(normalized)
            return
        try:
            hull = ConvexHull(normalized)
        except QhullError:
            self._set_planar_roof(normalized)
            return

        # Qhull's outward inequality is n·x + d <= 0. Only positive n_z
        # facets support the upper surface viewed from +Z.
        upper = hull.equations[:, 2] > 0
        corners = normalized[hull.simplices[upper]]
        equations = hull.equations[upper]
        xy = corners[:, :, :2]
        u, v = xy[:, 1] - xy[:, 0], xy[:, 2] - xy[:, 0]
        signed_area = u[:, 0] * v[:, 1] - u[:, 1] * v[:, 0]
        usable = signed_area != 0
        xy, equations, signed_area = xy[usable], equations[usable], signed_area[usable]
        if not len(xy):
            self._set_planar_roof(normalized)
            return
        edges = np.roll(xy, -1, axis=1) - xy
        inward = np.stack((-edges[:, :, 1], edges[:, :, 0]), axis=2)
        inward *= np.sign(signed_area)[:, None, None]
        inward /= np.linalg.norm(inward, axis=2, keepdims=True)
        self._facets = inward, np.einsum('fec,fec->fe', inward, xy), equations

    def _set_planar_roof(self, points):
        try:
            hull = ConvexHull(points[:, :2])
        except QhullError:
            return
        plane = np.zeros(3)
        if points[:, 2].any():
            design = np.column_stack((points[:, :2], np.ones(len(points))))
            plane, *_ = np.linalg.lstsq(design, points[:, 2], rcond=None)
            # For a numerically thin solid this remains a conservative roof.
            plane[2] += (points[:, 2] - design @ plane).max(initial=0)
        self._plane = hull.equations, plane

    def _profile(self, start, delta):
        if self._max_z is None:
            return None
        if self._plane is None and self._facets is None:
            # A collinear or point-like footprint has no stable upper facets.
            return np.array([0., 1.]), np.array([self._max_z, self._max_z])

        origin = (start[:2] - self._origin[:2]) / self._scale[:2]
        direction = delta[:2] / self._scale[:2]
        scale_z, origin_z = self._scale[2], self._origin[2]
        if self._plane is not None:
            equations, plane = self._plane
            low, high, hit = _clip_segment(-equations[:, :2] @ origin - equations[:, 2],
                                           -equations[:, :2] @ direction)
            if not hit:
                return None
            knots = np.array([low, high])
            height = (plane[:2] @ origin + plane[2]) + (plane[:2] @ direction) * knots
            return knots, origin_z + scale_z * height

        inward, edge_offset, equations = self._facets
        low, high, hit = _clip_segment(inward @ origin - edge_offset, inward @ direction)
        if not np.any(hit):
            return None
        knots = np.column_stack((low[hit], high[hit]))
        facets = equations[hit]
        intercept = facets[:, :2] @ origin + facets[:, 3]
        slope = facets[:, :2] @ direction
        heights = -(intercept[:, None] + slope[:, None] * knots) / facets[:, 2, None]
        heights = np.clip(heights, 0, 1)
        order = np.argsort(knots.ravel())
        times, z = knots.ravel()[order], heights.ravel()[order]
        first = np.r_[0, np.flatnonzero(np.diff(times) > _TOLERANCE) + 1]
        return times[first], origin_z + scale_z * np.maximum.reduceat(z, first)

    def route(self, start, end, clearance_mm, departure=None):
        """Return a polyline including lift, the upper roof and descent."""
        start = np.asarray(start, dtype=float).reshape(3)
        end = np.asarray(end, dtype=float).reshape(3)
        clearance = float(clearance_mm)
        if not np.isfinite(clearance) or clearance <= 0:
            raise ValueError('空走净空须为大于零的有限数值。')

        delta = end - start
        hulls = (self,) if departure is None else (self, departure)
        profiles = [hull._profile(start, delta) for hull in hulls]
        roofs = [profile for profile in profiles if profile is not None]
        knots = np.unique(np.concatenate(([0., 1.], *(times for times, _ in roofs))))
        height = start[2] + knots * delta[2]
        for times, z in roofs:
            within = (knots >= times[0] - _TOLERANCE) & (knots <= times[-1] + _TOLERANCE)
            height[within] = np.maximum(height[within], np.interp(knots[within], times, z))

        if not np.any(delta[:2]):
            lifted = start.copy()
            lifted[2] = height.max() + clearance
            return np.vstack((start, lifted, end))

        # A convex combination of roof heights on each knot interval stays at
        # or above either hull, including where their two envelopes intersect.
        middle = ((knots[1:-1] - knots[:-2]) / (knots[2:] - knots[:-2]))
        chord = height[:-2] + middle * (height[2:] - height[:-2])
        scale = np.ptp(height)
        keep = np.r_[True, np.abs(height[1:-1] - chord) > _TOLERANCE * scale, True]
        xy = start[:2] + knots[keep, None] * delta[:2]
        xy[[0, -1]] = start[:2], end[:2]
        return np.vstack((start, np.column_stack((xy, height[keep] + clearance)), end))
