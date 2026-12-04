#!/usr/bin/env python3
"""Extract per-keyframe lidar (ScanContext) and camera (CosPlace) descriptors from a ROS 2 bag.

Runs on the PC that has the bags: ROS 2 Humble (rosbag2_py, rclpy), torch, and the cslam package
installed (for the CosPlace model and its checkpoint).  NOT tested in the build sandbox (no ROS, no torch).

Step 0, find the topics (no cslam or torch needed):
    python3 fusion_extract.py --bag /path/to/bag --list
Step 1, one run per robot:
    python3 fusion_extract.py --bag /path/to/bag --robot 0 \
        --lidar /robot0/lidar_points --image /robot0/left/image_raw \
        --keyframes /path/to/run/robot0/pose_timestamps0.csv --out feats
  (pose_timestamps<r>.csv comes from a Swarm-SLAM run with evaluation.enable_pose_timestamps_recording: true)
Output: feats/robot<r>.npz with ids, stamps, sc (N,20,60), cp (N,64), lidar_dt, image_dt (s).

Keyframe timestamp file: the first column is read as the keyframe index / id and a column named like
'stamp', 'time' or 'timestamp' (ns, us, ms or s, auto-detected) as the time; if the header differs use
--id-col and --time-col.  Keyframes are matched to the nearest lidar scan and nearest image
(--tol seconds, default 0.06).
"""
import argparse
import csv
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


def open_reader(bag):
    import rosbag2_py
    storage = 'sqlite3'
    if os.path.isdir(bag):
        for f in os.listdir(bag):
            if f.endswith('.mcap'):
                storage = 'mcap'
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=storage),
           rosbag2_py.ConverterOptions('', ''))
    return r


def list_topics(bag):
    r = open_reader(bag)
    for t in sorted(r.get_all_topics_and_types(), key=lambda t: t.name):
        print('%-50s %s' % (t.name, t.type))


def read_keyframes(path, id_col=None, time_col=None):
    rows = list(csv.reader(open(path)))
    head = rows[0]
    try:
        float(head[0]); has_head = False
    except ValueError:
        has_head = True
    body = rows[1:] if has_head else rows
    names = [h.strip().lower() for h in head] if has_head else []
    ic = names.index(id_col.lower()) if (id_col and has_head) else 0
    if time_col is not None and has_head:
        tc = names.index(time_col.lower())
    else:
        tc = next((i for i, n in enumerate(names) if any(k in n for k in ('stamp', 'time'))), 1)
    ids = np.array([int(r[ic]) if r[ic].strip().lstrip('-').isdigit() else int(float(r[ic])) for r in body], dtype=np.int64)
    if 'sec' in names and 'nanosec' in names:   # cslam writes vertice_id,sec,nanosec
        t = np.array([int(r[names.index('sec')]) + int(r[names.index('nanosec')]) * 1e-9 for r in body])
        return ids, t
    t = np.array([float(r[tc]) for r in body])
    # auto-detect unit from magnitude (epoch seconds ~1e9, ms ~1e12, us ~1e15, ns ~1e18)
    m = np.median(np.abs(t))
    scale = 1.0 if m < 1e11 else 1e-3 if m < 1e14 else 1e-6 if m < 1e17 else 1e-9
    return ids, t * scale


def stamp_s(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def image_to_rgb(msg, compressed):
    import cv2
    if compressed:
        img = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
        return cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
    enc = msg.encoding
    ch = {'mono8': 1, 'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4}.get(enc)
    if ch is None:
        raise RuntimeError('unsupported image encoding ' + enc)
    img = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.width, ch)
    if enc == 'mono8':
        return np.repeat(img, 3, axis=2)
    if enc.startswith('bgr'):
        return img[:, :, 2::-1].copy()
    return img[:, :, :3].copy()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--bag', required=True)
    ap.add_argument('--list', action='store_true')
    ap.add_argument('--robot', type=int)
    ap.add_argument('--lidar'); ap.add_argument('--image')
    ap.add_argument('--gps', default=None, help='NavSatFix topic (e.g. /gnss/gps): lat/lon/alt stored per keyframe')
    ap.add_argument('--gps-tol', type=float, default=0.3)
    ap.add_argument('--keyframes')
    ap.add_argument('--id-col'); ap.add_argument('--time-col')
    ap.add_argument('--out', default='feats')
    ap.add_argument('--tol', type=float, default=0.06)
    ap.add_argument('--voxel', type=float, default=0.5)
    ap.add_argument('--checkpoint', default='resnet18_64.pth',
                    help='file name under the cslam share/models folder, or a full path')
    ap.add_argument('--crop', type=int, default=376)
    ap.add_argument('--dim', type=int, default=64)
    ap.add_argument('--backbone', default='resnet18')
    ap.add_argument('--no-image', action='store_true', help='lidar only (cp is filled with zeros)')
    a = ap.parse_args()

    if a.list:
        list_topics(a.bag); return
    for k in ('robot', 'lidar', 'keyframes'):
        if getattr(a, k) is None:
            ap.error('--%s is required' % k)
    if not a.no_image and not a.image:
        ap.error('--image is required (or --no-image)')

    import sc_fast
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    from cslam.lidar_pr.icp_utils import downsample, ros_pointcloud_to_points

    ids, kt = read_keyframes(a.keyframes, a.id_col, a.time_col)
    order = np.argsort(kt); ids, kt = ids[order], kt[order]
    n = len(ids)
    print('keyframes: %d, span %.1f s' % (n, kt[-1] - kt[0]))

    model = None
    if not a.no_image:
        from cslam.vpr.cosplace import CosPlace
        from ament_index_python.packages import get_package_share_directory
        ckpt = a.checkpoint
        if not os.path.isabs(ckpt):
            ckpt = os.path.join(get_package_share_directory('cslam'), 'models', ckpt)
        params = {'frontend.nn_checkpoint': ckpt, 'frontend.cosplace.descriptor_dim': a.dim,
                  'frontend.cosplace.backbone': a.backbone, 'frontend.image_crop_size': a.crop}

        class _Node:  # CosPlace only needs a logger-like node; give it the minimum
            def get_logger(self):
                class L:
                    info = warn = error = debug = staticmethod(lambda *x, **k: print(*x))
                return L()
        model = CosPlace(params, _Node())

    sc = np.zeros((n, *sc_fast.SHAPE), np.float32)
    cp = np.zeros((n, a.dim), np.float32)
    best_l = np.full(n, np.inf); best_i = np.full(n, np.inf)
    have_l = np.zeros(n, bool); have_i = np.zeros(n, bool)
    gps = np.full((n, 3), np.nan); best_g = np.full(n, np.inf)

    r = open_reader(a.bag)
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    for tp in (a.lidar,) + (() if a.no_image else (a.image,)):
        if tp not in types:
            sys.exit('topic %s not in bag; run with --list' % tp)
    import rosbag2_py
    r.set_filter(rosbag2_py.StorageFilter(topics=[a.lidar] + ([] if a.no_image else [a.image]) + ([a.gps] if a.gps else [])))  # skip imu/gnss, saves reading 40 GB
    msg_cls = {tp: get_message(types[tp]) for tp in (a.lidar, a.image, a.gps) if tp and tp in types}
    compressed = (not a.no_image) and types[a.image].endswith('CompressedImage')

    def nearest(t):
        i = np.searchsorted(kt, t)
        cands = [j for j in (i - 1, i) if 0 <= j < n]
        j = min(cands, key=lambda j: abs(kt[j] - t))
        return j, abs(kt[j] - t)

    seen = 0
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic != a.lidar and (a.no_image or topic != a.image) and topic != a.gps:
            continue
        msg = deserialize_message(data, msg_cls[topic])
        t = stamp_s(msg)
        j, dt = nearest(t)
        if topic == a.gps:
            if dt <= a.gps_tol and dt < best_g[j] and not (msg.latitude == 0 and msg.longitude == 0) \
                    and np.isfinite(msg.latitude):
                gps[j] = (msg.latitude, msg.longitude, msg.altitude); best_g[j] = dt
            continue
        if dt > a.tol:
            continue
        if topic == a.lidar:
            if dt < best_l[j]:
                pts = np.asarray(downsample(ros_pointcloud_to_points(msg), a.voxel).points)
                sc[j] = sc_fast.ptcloud2sc(pts); best_l[j] = dt; have_l[j] = True
        else:
            if dt < best_i[j]:
                cp[j] = np.asarray(model.compute_embedding(image_to_rgb(msg, compressed))).ravel()
                best_i[j] = dt; have_i[j] = True
        seen += 1
        if seen % 500 == 0:
            print('  processed %d matching messages' % seen)

    ok = have_l & (have_i | a.no_image)
    if a.gps:
        print('keyframes with a GPS fix: %d of %d' % (np.isfinite(gps[:, 0]).sum(), n))
    print('keyframes with lidar %d, image %d, both %d of %d' % (have_l.sum(), have_i.sum(), ok.sum(), n))
    if ok.sum() == 0:
        sys.exit('no keyframe matched; check topics and the time unit of the keyframe file')
    os.makedirs(a.out, exist_ok=True)
    out = os.path.join(a.out, 'robot%d.npz' % a.robot)
    np.savez_compressed(out, ids=ids[ok], stamps=kt[ok], sc=sc[ok], cp=cp[ok], gps=gps[ok],
                        lidar_dt=best_l[ok], image_dt=np.where(np.isfinite(best_i[ok]), best_i[ok], -1))
    print('wrote', out)


if __name__ == '__main__':
    main()
