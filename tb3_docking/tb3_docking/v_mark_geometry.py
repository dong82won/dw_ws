"""ROS-independent V-mark detection geometry.

Pipeline:
    LaserScan arrays -> filtered xy points -> clusters -> line fits -> V pair.

Kept free of rclpy so it can be unit-tested without a ROS environment.
"""

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np


@dataclass
class VMarkParams:
    intensity_min: float = 50.0  # TODO: calibrate with real LD08 confidence values
    range_min: float = 0.05  # m
    range_max: float = 3.5  # m
    cluster_gap: float = (
        0.05  # m, split a cluster when consecutive points are farther apart
    )
    min_points: int = 8  # points required per arm
    min_arm_length: float = 0.05  # m
    max_arm_length: float = 0.8  # m
    # m, RMS distance from points to fitted line. Sim LiDAR noise (sigma 0.01 m) gives RMS ~0.010,
    # so 0.01 rejects good arms about half the time. TODO: recalibrate with real LD08 noise.
    max_line_residual: float = 0.02
    v_angle_min_deg: float = 60.0  # opening angle of the V
    v_angle_max_deg: float = 150.0
    max_apex_distance: float = 2.0  # m, apex must be within this range of the sensor
    # m, split a contiguous run of points at a corner when a point deviates this far from
    # the chord. The two arms of a V touch at the apex, so without this split they merge.
    corner_split_dev: float = 0.04


@dataclass
class VMarkDetection:
    apex: tuple[float, float]  # (x, y) in scan frame
    heading: float  # rad, direction from apex into the V opening
    opening_angle_deg: float
    arm_points: tuple[int, int]  # point counts of the two arms


def scan_to_points(
    ranges: Sequence[float],
    intensities: Sequence[float],
    angle_min: float,
    angle_increment: float,
    params: VMarkParams,
) -> np.ndarray:
    """Return (N, 2) xy points of beams that are valid and bright enough, in scan order."""
    r = np.asarray(ranges, dtype=float)
    inten = np.asarray(intensities, dtype=float)
    if inten.size != r.size:
        # Some drivers leave intensities empty; without them nothing can be detected.
        return np.empty((0, 2))

    angles = angle_min + angle_increment * np.arange(r.size)
    mask = (
        np.isfinite(r)
        & np.isfinite(inten)
        & (r >= params.range_min)
        & (r <= params.range_max)
        & (inten >= params.intensity_min)
    )
    x = r[mask] * np.cos(angles[mask])
    y = r[mask] * np.sin(angles[mask])
    return np.column_stack((x, y))


def cluster_points(points: np.ndarray, max_gap: float) -> list[np.ndarray]:
    """Split ordered points into clusters where consecutive points are more than max_gap apart."""
    if len(points) == 0:
        return []
    gaps = np.linalg.norm(np.diff(points, axis=0), axis=1)
    split_idx = np.flatnonzero(gaps > max_gap) + 1
    return [seg for seg in np.split(points, split_idx) if len(seg) > 0]


def fit_line(points: np.ndarray) -> tuple[np.ndarray, np.ndarray, float]:
    """Total-least-squares line fit. Returns (centroid, unit direction, RMS residual)."""
    centroid = points.mean(axis=0)
    _, _, vt = np.linalg.svd(points - centroid, full_matrices=False)
    direction = vt[0]
    normal = vt[1]
    residual = float(np.sqrt(np.mean(((points - centroid) @ normal) ** 2)))
    return centroid, direction, residual


def split_at_corners(points: np.ndarray, max_dev: float) -> list[np.ndarray]:
    """Iterative end-point fit: split an ordered point run at its sharpest corner.

    Recursively splits at the point farthest from the chord between the run's ends while that
    distance exceeds max_dev. A straight run is returned unchanged; a V (two arms meeting at the
    apex) is returned as two runs that both include the apex point.
    """
    if len(points) < 3:
        return [points]
    a, b = points[0], points[-1]
    d = b - a
    length = float(np.linalg.norm(d))
    rel = points - a
    if length < 1e-9:
        dist = np.linalg.norm(rel, axis=1)
    else:
        dist = np.abs(rel[:, 0] * d[1] - rel[:, 1] * d[0]) / length
    k = int(np.argmax(dist))
    if dist[k] <= max_dev:
        return [points]
    return split_at_corners(points[: k + 1], max_dev) + split_at_corners(
        points[k:], max_dev
    )


def _intersect_lines(
    p1: np.ndarray, d1: np.ndarray, p2: np.ndarray, d2: np.ndarray
) -> np.ndarray | None:
    """Intersection of p1 + t*d1 and p2 + s*d2, or None if (nearly) parallel."""
    a = np.column_stack((d1, -d2))
    if abs(np.linalg.det(a)) < 1e-6:
        return None
    t, _ = np.linalg.solve(a, p2 - p1)
    return p1 + t * d1


def detect_v_mark(points: np.ndarray, params: VMarkParams) -> VMarkDetection | None:
    """Find the best V pair among clusters of bright points. Returns None if no V is found."""
    arms = []
    runs = (
        run
        for cluster in cluster_points(points, params.cluster_gap)
        for run in split_at_corners(cluster, params.corner_split_dev)
    )
    for seg in runs:
        if len(seg) < params.min_points:
            continue
        centroid, direction, residual = fit_line(seg)
        length = float(np.ptp(seg @ direction))
        if residual > params.max_line_residual:
            continue
        if not (params.min_arm_length <= length <= params.max_arm_length):
            continue
        arms.append((seg, centroid, direction))

    best: VMarkDetection | None = None
    best_score = float("inf")
    for i in range(len(arms)):
        for j in range(i + 1, len(arms)):
            seg_a, c_a, d_a = arms[i]
            seg_b, c_b, d_b = arms[j]

            apex = _intersect_lines(c_a, d_a, c_b, d_b)
            if apex is None or np.linalg.norm(apex) > params.max_apex_distance:
                continue

            # Arm vectors point from the apex outward, toward each arm's centroid.
            u_a = c_a - apex
            u_b = c_b - apex
            norm_a, norm_b = np.linalg.norm(u_a), np.linalg.norm(u_b)
            if norm_a < 1e-6 or norm_b < 1e-6:
                continue
            u_a, u_b = u_a / norm_a, u_b / norm_b

            opening = math.degrees(math.acos(float(np.clip(u_a @ u_b, -1.0, 1.0))))
            if not (params.v_angle_min_deg <= opening <= params.v_angle_max_deg):
                continue

            # Prefer the pair whose arms are fitted best.
            score = float(np.linalg.norm(seg_a - c_a) + np.linalg.norm(seg_b - c_b))
            if score < best_score:
                bisector = u_a + u_b
                heading = math.atan2(bisector[1], bisector[0])
                best_score = score
                best = VMarkDetection(
                    apex=(float(apex[0]), float(apex[1])),
                    heading=heading,
                    opening_angle_deg=opening,
                    arm_points=(len(seg_a), len(seg_b)),
                )
    return best
