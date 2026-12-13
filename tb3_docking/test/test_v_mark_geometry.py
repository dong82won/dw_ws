import math

import numpy as np
from tb3_docking.v_mark_geometry import (
    VMarkParams,
    cluster_points,
    detect_v_mark,
    scan_to_points,
    split_at_corners,
)


def _v_points(apex, heading_deg, half_angle_deg, arm_len, n):
    """Points along two arms of a V, apex at `apex`, opening toward heading_deg."""
    pts = []
    for sign in (+1, -1):
        ang = math.radians(heading_deg + sign * half_angle_deg)
        d = np.array([math.cos(ang), math.sin(ang)])
        for t in np.linspace(0.1, arm_len, n):
            pts.append(np.asarray(apex) + t * d)
    return np.array(pts)


def test_detects_v_with_expected_apex_and_heading():
    params = VMarkParams(cluster_gap=0.2, min_points=5, max_line_residual=0.01)
    pts = _v_points(
        apex=(1.0, 0.0), heading_deg=0.0, half_angle_deg=45.0, arm_len=0.4, n=30
    )
    det = detect_v_mark(pts, params)
    assert det is not None
    assert abs(det.apex[0] - 1.0) < 1e-3 and abs(det.apex[1]) < 1e-3
    assert abs(det.heading) < 1e-3
    assert abs(det.opening_angle_deg - 90.0) < 1e-2


def test_no_detection_on_single_line():
    params = VMarkParams(cluster_gap=0.2, min_points=5)
    line = np.column_stack((np.linspace(0.5, 1.0, 40), np.full(40, 0.3)))
    assert detect_v_mark(line, params) is None


def test_scan_filter_by_intensity_and_range():
    params = VMarkParams(intensity_min=50.0, range_min=0.1, range_max=2.0)
    ranges = [1.0, 1.0, 5.0, 1.0, float("nan")]
    intens = [100.0, 10.0, 100.0, 100.0, 100.0]
    pts = scan_to_points(ranges, intens, 0.0, 0.1, params)
    # only index 0 (bright, in range) and index 3 (bright, in range) survive
    assert len(pts) == 2


def test_cluster_splits_on_gap():
    pts = np.array([[0.0, 0.0], [0.01, 0.0], [1.0, 0.0], [1.01, 0.0]])
    clusters = cluster_points(pts, max_gap=0.05)
    assert [len(c) for c in clusters] == [2, 2]


def test_detects_v_when_arms_touch_at_apex():
    # Dense, gap-free scan points: the arms are contiguous through the apex, so the
    # corner split (not a cluster gap) must separate them.
    params = VMarkParams(cluster_gap=0.05, min_points=5, max_line_residual=0.02)
    pts = _v_points(
        apex=(1.5, 0.0), heading_deg=0.0, half_angle_deg=65.0, arm_len=0.5, n=200
    )
    det = detect_v_mark(pts, params)
    assert det is not None
    assert abs(det.apex[0] - 1.5) < 1e-2 and abs(det.apex[1]) < 1e-2
    assert abs(det.opening_angle_deg - 130.0) < 1.0


def test_split_at_corners_keeps_straight_run_whole():
    line = np.column_stack((np.linspace(0.0, 0.5, 50), np.zeros(50)))
    assert len(split_at_corners(line, max_dev=0.04)) == 1


def test_split_at_corners_splits_v():
    # Ordered scan-like run: arm A from its tip to the apex, then arm B from the apex to its tip.
    def arm(sign):
        d = np.array([math.cos(math.radians(sign * 65.0)), math.sin(math.radians(sign * 65.0))])
        return np.array([[1.5, 0.0] + t * d for t in np.linspace(0.0, 0.5, 100)])

    arm_a = arm(+1)  # apex -> tip
    arm_b = arm(-1)  # apex -> tip
    ordered = np.vstack((arm_a[::-1], arm_b[1:]))  # tip -> apex -> tip, contiguous
    runs = split_at_corners(ordered, max_dev=0.04)
    assert len(runs) == 2


def test_detects_130_degree_v_mark():
    # Matches the simulated V mark: 130 deg opening, heading along +x.
    params = VMarkParams(cluster_gap=0.2, min_points=5, max_line_residual=0.01)
    pts = _v_points(
        apex=(1.5, 0.0), heading_deg=0.0, half_angle_deg=65.0, arm_len=0.25, n=30
    )
    det = detect_v_mark(pts, params)
    assert det is not None
    assert abs(det.opening_angle_deg - 130.0) < 1e-2
