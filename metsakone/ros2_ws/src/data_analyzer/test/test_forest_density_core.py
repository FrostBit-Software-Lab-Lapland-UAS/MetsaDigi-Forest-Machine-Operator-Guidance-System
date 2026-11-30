"""
Tests for forest_density_core against a synthetic forest.

A simulated Ouster OS1-64 (64 channels, +-22.5 deg, 1024 columns) ray-casts a
flat ground plane and vertical cylinders while driving along the x axis, so
the whole pipeline (accumulator, ground model, multi-slice stem fitting, tree
map and felling detection) runs on realistic geometry without ROS or CARLA.
"""

import math

import numpy as np
import pytest

from data_analyzer import forest_density_core as fdc

SENSOR_HEIGHT = 2.5
SCAN_HZ = 10.0
SPEED = 1.0   # m/s along +x


def make_forest(seed=1):
    """Trees (x, y, r) with at least 2.5 m spacing, none on the strip road |y| < 2."""
    rng = np.random.default_rng(seed)
    trees = []
    while len(trees) < 40:
        x, y = rng.uniform(-8.0, 26.0), rng.uniform(-13.0, 13.0)
        if abs(y) < 2.0:
            continue
        if all(math.hypot(x - tx, y - ty) > 2.5 for tx, ty, _ in trees):
            trees.append((x, y, float(rng.uniform(0.08, 0.20))))
    return trees


def simulate_scan(sensor_xy, trees, noise_rng, n_cols=1024, channels=64, max_range=30.0):
    """Points of one full revolution in the sensor frame (level sensor, axes aligned with map)."""
    elev = np.radians(np.linspace(-22.5, 22.5, channels))
    az = np.linspace(-np.pi, np.pi, n_cols, endpoint=False)
    e, a = np.meshgrid(elev, az, indexing='ij')
    d = np.stack((np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)), axis=-1).reshape(-1, 3)

    t = np.full(len(d), np.inf)
    down = d[:, 2] < 0
    t[down] = -SENSOR_HEIGHT / d[down, 2]

    sx, sy = sensor_xy
    a2 = d[:, 0] ** 2 + d[:, 1] ** 2
    for cx, cy, r in trees:
        ox, oy = sx - cx, sy - cy
        b = d[:, 0] * ox + d[:, 1] * oy
        c = ox * ox + oy * oy - r * r
        disc = b * b - a2 * c
        ok = disc >= 0
        th = np.full(len(d), np.inf)
        th[ok] = (-b[ok] - np.sqrt(disc[ok])) / a2[ok]
        z_hit = SENSOR_HEIGHT + th * d[:, 2]
        hit = ok & (th > 0) & (z_hit >= 0.0) & (z_hit <= 12.0)
        t = np.where(hit & (th < t), th, t)

    keep = t < max_range
    pts = d[keep] * t[keep, None]
    return pts + noise_rng.normal(0.0, 0.01, pts.shape)


def sensor_matrix(x, y):
    return fdc.transform_to_matrix(x, y, SENSOR_HEIGHT, 0.0, 0.0, 0.0, 1.0)


def drive(est, trees, t_start, duration_s, x_start, noise_rng):
    """Feed scans while driving; returns (end time, end x, felling events)."""
    events = []
    n = int(round(duration_s * SCAN_HZ))
    t, x = t_start, x_start
    for _ in range(n):
        local = simulate_scan((x, 0.0), trees, noise_rng)
        out = est.process(local, sensor_matrix(x, 0.0), t)
        events.extend(out['felled'])
        t += 1.0 / SCAN_HZ
        x += SPEED / SCAN_HZ
    return t, x, events


@pytest.fixture(scope='module')
def driven():
    trees = make_forest()
    est = fdc.ForestDensityEstimator(seed=0)
    noise_rng = np.random.default_rng(5)
    t, x, events = drive(est, trees, 100.0, 6.0, 0.0, noise_rng)
    return trees, est, t, x, events, noise_rng


def test_confirmed_trees_are_real_and_dbh_is_accurate(driven):
    trees, est, _, _, events, _ = driven
    assert events == []
    confirmed = [t for t in est.tree_map.trees.values() if t['hits'] >= fdc.CONFIRM_HITS]
    assert len(confirmed) >= 10
    dbh_err = []
    for t in confirmed:
        d, (cx, cy, r) = min((math.hypot(t['x'] - cx, t['y'] - cy), (cx, cy, r))
                             for cx, cy, r in trees)
        assert d < 0.10, 'confirmed tree does not match any real stem'
        dbh_err.append(abs(float(np.median(t['dbh_list'])) - 2 * r))
    assert np.median(dbh_err) < 0.02


def test_plot_metrics_match_ground_truth(driven):
    trees, est, _, x, _, _ = driven
    in_plot, stems_ha, ba_ha = est.tree_map.get_metrics((x - SPEED / SCAN_HZ, 0.0))
    truth = [(cx, cy, r) for cx, cy, r in trees
             if math.hypot(cx - (x - SPEED / SCAN_HZ), cy) <= fdc.SAMPLE_RADIUS]
    plot_m2 = math.pi * fdc.SAMPLE_RADIUS ** 2
    true_ba_ha = sum(math.pi * r * r for _, _, r in truth) * 1e4 / plot_m2
    # Occlusion can hide a stem or two, so allow a small shortfall but no excess.
    assert len(truth) - 3 <= len(in_plot) <= len(truth)
    assert stems_ha == pytest.approx(len(in_plot) * 1e4 / plot_m2)
    assert ba_ha == pytest.approx(true_ba_ha, rel=0.25)


def test_removed_tree_is_detected_as_felled(driven):
    trees, est, t, x, _, noise_rng = driven
    # Pick a confirmed tree 6-12 m away and cut it down.
    candidates = []
    for tid, tr in est.tree_map.trees.items():
        d = math.hypot(tr['x'] - x, tr['y'])
        if tr['hits'] >= fdc.CONFIRM_HITS and tr['status'] == 'standing' and 6.0 <= d <= 12.0:
            candidates.append((d, tid, tr))
    assert candidates
    _, tid, tr = min(candidates)
    remaining = [c for c in trees if math.hypot(c[0] - tr['x'], c[1] - tr['y']) > 0.3]
    assert len(remaining) == len(trees) - 1

    _, _, events = drive(est, remaining, t, 3.0, x, noise_rng)
    felled_ids = [e[0] for e in events]
    assert felled_ids == [tid]
    assert est.tree_map.trees[tid]['status'] == 'felled'


def test_pointcloud2_to_xyz_reads_padded_fields():
    class Field:
        def __init__(self, name, offset):
            self.name, self.offset, self.datatype, self.count = name, offset, 7, 1

    pts = np.array([[1.0, 2.0, 3.0], [np.nan, 0.0, 0.0], [4.0, 5.0, 6.0]], dtype=np.float32)
    rec = np.zeros(3, dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('pad', '<f4'),
                             ('intensity', '<f4')])
    rec['x'], rec['y'], rec['z'] = pts[:, 0], pts[:, 1], pts[:, 2]

    class Msg:
        fields = [Field('x', 0), Field('y', 4), Field('z', 8), Field('intensity', 16)]
        is_bigendian = False
        point_step = 20
        height, width = 1, 3
        row_step = 60
        data = rec.tobytes()

    xyz = fdc.pointcloud2_to_xyz(Msg())
    np.testing.assert_allclose(xyz, [[1, 2, 3], [4, 5, 6]])


def test_transform_to_matrix_yaw_90():
    s = math.sqrt(0.5)
    m = fdc.transform_to_matrix(1.0, 2.0, 3.0, 0.0, 0.0, s, s)
    np.testing.assert_allclose(m @ [1.0, 0.0, 0.0, 1.0], [1.0, 3.0, 3.0, 1.0], atol=1e-12)
