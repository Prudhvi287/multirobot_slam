#!/usr/bin/env python3
"""Build a keyframe list straight from a bag (for a robot whose Swarm-SLAM run wrote no pose_timestamps).

A keyframe is a lidar scan taken once the GPS position has moved at least --dist metres since the previous keyframe.
Output has the same columns as cslam's pose_timestamps<r>.csv (vertice_id,sec,nanosec), ids 0..N-1.
Calibrate --dist on a robot that has real keyframes: run it on that robot's bag and pick the value that gives about
the same count (Graco-0 has 771).

    python3 make_keyframes.py --bag ../datasets/Graco_Ground/Graco-1 --lidar /velodyne/points \
        --gps /gnss/gps --dist 1.0 --out kf/pose_timestamps1.csv
"""
import argparse
import bisect
import math

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bag', required=True); ap.add_argument('--lidar', required=True)
    ap.add_argument('--gps', required=True); ap.add_argument('--dist', type=float, default=1.0)
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=[a.lidar, a.gps]))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    cls = {k: get_message(types[k]) for k in (a.lidar, a.gps)}
    scans, fixes = [], []
    while r.has_next():
        topic, data, _ = r.read_next()
        m = deserialize_message(data, cls[topic])
        ns = (m.header.stamp.sec, m.header.stamp.nanosec)
        t = ns[0] + ns[1] * 1e-9
        if topic == a.gps:
            if m.latitude == 0 and m.longitude == 0:
                continue
            fixes.append((t, m.latitude, m.longitude))
        else:
            scans.append((t, ns))
    scans.sort(); fixes.sort()
    ts = [f[0] for f in fixes]
    lat0, lon0 = fixes[0][1], fixes[0][2]
    R = 6378137.0
    def xy(f):
        return (R * math.radians(f[2] - lon0) * math.cos(math.radians(lat0)), R * math.radians(f[1] - lat0))
    kfs, last = [], None
    for t, ns in scans:
        i = bisect.bisect_left(ts, t)
        c = [j for j in (i - 1, i) if 0 <= j < len(fixes)]
        j = min(c, key=lambda j: abs(ts[j] - t))
        if abs(ts[j] - t) > 0.5:
            continue
        p = xy(fixes[j])
        if last is None or math.hypot(p[0] - last[0], p[1] - last[1]) >= a.dist:
            kfs.append(ns); last = p
    with open(a.out, 'w') as f:
        f.write('vertice_id,sec,nanosec\n')
        for k, (s, n) in enumerate(kfs):
            f.write('%d,%d,%d\n' % (k, s, n))
    print('scans %d, gps fixes %d -> %d keyframes (dist %.2f m) -> %s' % (len(scans), len(fixes), len(kfs), a.dist, a.out))


if __name__ == '__main__':
    main()
