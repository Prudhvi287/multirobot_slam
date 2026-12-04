#!/usr/bin/env python3
"""How big is the verification payload? Measures the point cloud Swarm-SLAM sends for a registration, on your own bags.

Swarm-SLAM sends the voxel-downsampled keyframe cloud (frontend.voxel_size, default 0.5 m) as float32 xyz = 12 bytes per point
(lidar_handler_node.py: send_local_descriptors_request). This script takes a sample of keyframes of one robot, downsamples each
scan at several voxel sizes and reports points and bytes: raw float32, and a compressed form (coordinates quantised to 0.1 m,
sorted, delta-coded, zlib). Then it estimates the total verification traffic = registrations x cloud bytes and compares it with
the descriptor traffic (keyframes x 4800 B). Runs where the ROS 2 bag is (rosbag2_py, cslam installed). Reads only the lidar topic.

Usage:  python3 cloud_size.py --bag /path/to/Graco-0 --lidar /velodyne/points --npz feats/robot0.npz --n 100 \
            --registrations 177 --keyframes 2672
        (--registrations: total_nb_successful_matches + total_nb_failed_matches from log.csv; --keyframes: nb_vertices)
        python3 cloud_size.py --selftest      (checks the size/compression code on a synthetic scan, no ROS needed)
"""
import argparse, os, sys, zlib
import numpy as np

VOXELS = [0.25, 0.5, 1.0, 2.0]

def voxel_down(p, v):
    """Centroid per voxel (same rule as Open3D voxel_down_sample)."""
    p = p[np.isfinite(p).all(axis=1)]
    k = np.floor(p / v).astype(np.int64)
    _, inv, cnt = np.unique(k, axis=0, return_inverse=True, return_counts=True)
    inv = inv.ravel()
    out = np.zeros((len(cnt), 3))
    for d in range(3):
        out[:, d] = np.bincount(inv, weights=p[:, d]) / cnt
    return out

def compressed_bytes(p, q=0.1):
    """Quantise to q metres (int16), sort lexicographically, delta-code, zlib level 9."""
    k = np.round(p / q).astype(np.int64)
    k = np.clip(k, -32768, 32767).astype(np.int16)
    k = k[np.lexsort((k[:, 2], k[:, 1], k[:, 0]))]
    d = np.diff(k.astype(np.int32), axis=0, prepend=k[:1].astype(np.int32)).astype(np.int16)
    return len(zlib.compress(d.tobytes(), 9))

def measure(points):
    row = {'raw_points': len(points)}
    for v in VOXELS:
        c = voxel_down(points, v)
        row[v] = (len(c), 12 * len(c), compressed_bytes(c))
    return row

def report(rows, registrations, keyframes, desc_bytes=4800):
    print('\nscans measured: %d (raw points per scan, median %d)' % (len(rows), np.median([r['raw_points'] for r in rows])))
    print('%-8s %12s %14s %16s %22s' % ('voxel m', 'points', 'float32 B', 'compressed B', 'verification total MB'))
    for v in VOXELS:
        n = np.median([r[v][0] for r in rows]); f = np.median([r[v][1] for r in rows]); z = np.median([r[v][2] for r in rows])
        print('%-8.2f %12d %14d %16d %14.2f / %.2f' % (v, n, f, z, registrations * f / 1e6, registrations * z / 1e6))
    print('\ndescriptor traffic (keyframes x %d B): %.2f MB' % (desc_bytes, keyframes * desc_bytes / 1e6))
    f05 = np.median([r[0.5][1] for r in rows]) if 0.5 in VOXELS else float('nan')
    print('verification traffic at the default 0.5 m voxel, float32: %.2f MB  -> %.0f%% of (descriptors + verification)'
          % (registrations * f05 / 1e6, 100 * registrations * f05 / (registrations * f05 + keyframes * desc_bytes)))

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--bag'); ap.add_argument('--lidar'); ap.add_argument('--npz')
    ap.add_argument('--n', type=int, default=100); ap.add_argument('--tol', type=float, default=0.06)
    ap.add_argument('--registrations', type=int, default=177); ap.add_argument('--keyframes', type=int, default=2672)
    ap.add_argument('--selftest', action='store_true')
    a = ap.parse_args()
    if a.selftest:
        rng = np.random.default_rng(0)
        r = rng.uniform(2, 60, 20000); th = rng.uniform(0, 2 * np.pi, 20000)
        pts = np.c_[r * np.cos(th), r * np.sin(th), rng.normal(0, 0.5, 20000)]
        row = measure(pts); print({k: v for k, v in row.items()})
        assert row[0.5][0] < row[0.25][0] < row['raw_points'] and row[2.0][0] < row[1.0][0] < row[0.5][0]
        assert all(row[v][2] < row[v][1] for v in VOXELS)
        report([row], 177, 2672); print('selftest ok'); return
    for k in ('bag', 'lidar', 'npz'):
        if getattr(a, k) is None: ap.error('--%s is required' % k)
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    from cslam.lidar_pr.icp_utils import ros_pointcloud_to_points
    st = np.load(a.npz)['stamps']; idx = np.linspace(0, len(st) - 1, min(a.n, len(st))).astype(int)
    tg = np.sort(st[idx]); done = np.zeros(len(tg), bool); best = np.full(len(tg), np.inf); rows = [None] * len(tg)
    storage = 'sqlite3'
    if os.path.isdir(a.bag) and any(f.endswith('.mcap') for f in os.listdir(a.bag)): storage = 'mcap'
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id=storage), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    if a.lidar not in types: sys.exit('topic %s not in the bag' % a.lidar)
    r.set_filter(rosbag2_py.StorageFilter(topics=[a.lidar])); cls = get_message(types[a.lidar])
    while r.has_next():
        topic, data, _ = r.read_next()
        msg = deserialize_message(data, cls); t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        i = np.searchsorted(tg, t); c = [j for j in (i - 1, i) if 0 <= j < len(tg)]
        if not c: continue
        j = min(c, key=lambda j: abs(tg[j] - t)); dt = abs(tg[j] - t)
        if dt <= a.tol and dt < best[j]:
            rows[j] = measure(np.asarray(ros_pointcloud_to_points(msg), float)[:, :3]); best[j] = dt
            if (~np.array([x is None for x in rows])).sum() % 20 == 0: print('  measured', sum(x is not None for x in rows), 'of', len(tg), flush=True)
    rows = [x for x in rows if x is not None]
    if not rows: sys.exit('no scan matched the keyframe stamps; check --lidar and --npz')
    report(rows, a.registrations, a.keyframes)

if __name__ == '__main__':
    main()
