#!/usr/bin/env python3
"""Verification-payload study: does registration still work when the cloud that is SENT is coarser and compressed?

Swarm-SLAM verifies a loop-closure candidate by sending the keyframe cloud (voxel-downsampled at frontend.voxel_size = 0.5 m, float32 xyz,
12 B per point) to the other robot, which registers it with TEASER++ (FPFH correspondences, min inliers 60) and ICP.
This script takes candidate pairs from fusion_analyze's candidates.csv (true pairs: GPS distance < --pos-m; false pairs: GPS distance > --neg-m,
chosen among those whose lidar similarity looks plausible), reads both scans from the bags, and for each payload variant
  voxel size v of the cloud (both robots downsample at v), sent as float32 (12 B/pt)  or  quantised to 0.1 m + sorted + delta + zlib
runs the SAME registration code (cslam icp_utils.compute_transform when cslam is importable, else an Open3D FPFH-RANSAC+ICP fallback).
Reported per variant: bytes per cloud; true pairs registered (valid) and agreeing with the stock result (translation < 0.5 m, rotation < 2 deg);
false pairs accepted (the flag Swarm-SLAM uses); and the total front-end traffic estimate with the descriptor traffic.
Stock = voxel 0.5 m, float32.

Usage (ROS 2 + cslam sourced):
  python3 verify_payload_study.py --feat feats --cand results10/candidates.csv \
     --bags 0=/path/Graco-0,1=/path/Graco-1,2=/path/Graco-2 --lidar /velodyne/points --n 40 --out payload_results \
     --registrations 177 --keyframes 2672
  python3 verify_payload_study.py --synthetic       (end-to-end check on synthetic scenes, no ROS, uses the Open3D fallback)
"""
import argparse, csv, glob, json, os, sys, time, zlib
import numpy as np

LOW = (1 << 48) - 1
VOXELS = [0.5, 0.75, 1.0, 1.5, 2.0]

# ---------- payload ----------
def voxel_down(p, v):
    p = p[np.isfinite(p).all(axis=1)]
    k = np.floor(p / v).astype(np.int64)
    _, inv, cnt = np.unique(k, axis=0, return_inverse=True, return_counts=True)
    inv = inv.ravel(); out = np.zeros((len(cnt), 3))
    for d in range(3): out[:, d] = np.bincount(inv, weights=p[:, d]) / cnt
    return out

def encode(p, mode, q=0.1):
    """returns (received points, bytes). mode 'f32' = float32 xyz; 'q' = quantised (q m), sorted, delta-coded, zlib."""
    if mode in ('f32', 'rep'):
        r = p.astype(np.float32).astype(np.float64); return r, 12 * len(p)
    if mode == 'sort':      # lossless, only the point order changes
        r = p.astype(np.float32).astype(np.float64); r = r[np.lexsort((r[:, 2], r[:, 1], r[:, 0]))]; return r, 12 * len(p)
    if mode == 'jit':       # 3 mm gaussian noise, order kept
        r = p.astype(np.float32).astype(np.float64) + np.random.default_rng(0).normal(0, 0.003, p.shape); return r, 12 * len(p)
    k = np.clip(np.round(p / q), -32768, 32767).astype(np.int16)
    o = np.lexsort((k[:, 2], k[:, 1], k[:, 0])); k = k[o]
    d = np.diff(k.astype(np.int32), axis=0, prepend=k[:1].astype(np.int32)).astype(np.int16)
    return k.astype(np.float64) * q, len(zlib.compress(d.tobytes(), 9))

# ---------- registration ----------
_REG = {}
def get_reg(min_inliers):
    import open3d as o3d
    try:
        from cslam.lidar_pr.icp_utils import compute_transform
        def reg(src, dst, voxel):
            tf, ok = compute_transform(src, dst, voxel, min_inliers)
            T = np.eye(4)
            from scipy.spatial.transform import Rotation as R
            T[:3, :3] = R.from_quat([tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w]).as_matrix()
            T[:3, 3] = [tf.translation.x, tf.translation.y, tf.translation.z]
            return bool(ok), T
        _REG['name'] = 'cslam TEASER++ (stock)'; return reg
    except Exception as e:
        print('cslam registration not available (%s): using the Open3D FPFH-RANSAC + ICP fallback' % type(e).__name__)
        def reg(src, dst, voxel):
            def feat(pc):
                pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=voxel * 2, max_nn=30))
                return o3d.pipelines.registration.compute_fpfh_feature(pc, o3d.geometry.KDTreeSearchParamHybrid(radius=voxel * 5, max_nn=100))
            fs, fd = feat(src), feat(dst)
            r = o3d.pipelines.registration.registration_ransac_based_on_feature_matching(
                src, dst, fs, fd, True, voxel * 1.5, o3d.pipelines.registration.TransformationEstimationPointToPoint(False), 3, [],
                o3d.pipelines.registration.RANSACConvergenceCriteria(1500, 0.99))
            icp = o3d.pipelines.registration.registration_icp(src, dst, voxel * 1.5, r.transformation,
                      o3d.pipelines.registration.TransformationEstimationPointToPoint())
            return icp.fitness > 0.35, np.array(icp.transformation)
        _REG['name'] = 'Open3D FPFH-RANSAC + ICP (FALLBACK, not the stock TEASER++)'; return reg

def pcd(p):
    import open3d as o3d
    c = o3d.geometry.PointCloud(); c.points = o3d.utility.Vector3dVector(np.asarray(p, float)); return c

def pose_diff(T1, T2):
    from scipy.spatial.transform import Rotation as R
    d = np.linalg.inv(T1) @ T2
    return float(np.linalg.norm(d[:3, 3])), float(np.degrees(np.linalg.norm(R.from_matrix(d[:3, :3]).as_rotvec())))

# ---------- inputs ----------
def load_ids(feat):
    out = {}
    for p in sorted(glob.glob(os.path.join(feat, 'robot*.npz'))):
        r = int(os.path.basename(p)[5:-4]); z = np.load(p)
        ids = z['ids'].astype(np.int64) & LOW
        if len(np.unique(ids)) < len(ids): ids = np.arange(len(ids), dtype=np.int64)
        out[r] = (ids, z['stamps'])
    return out

def pick_pairs(path, n, pos_m, neg_m, seed):
    rows = [r for r in csv.DictReader(open(path)) if r['source'] == 'lidar']
    for r in rows: r['d'] = float(r['gps_dist_m']); r['s'] = float(r['s_lidar'])
    pos = [r for r in rows if r['d'] < pos_m]
    if not pos: sys.exit('no true candidates in %s' % path)
    thr = np.quantile([r['s'] for r in pos], 0.25)
    neg = [r for r in rows if r['d'] > neg_m and r['s'] >= thr]     # plausible-looking false candidates
    rng = np.random.default_rng(seed)
    sp = [pos[i] for i in rng.permutation(len(pos))[:n]]; sn = [neg[i] for i in rng.permutation(len(neg))[:n]]
    print('true pairs available %d (using %d); plausible false pairs available %d (using %d, similarity >= %.3f)' % (len(pos), len(sp), len(neg), len(sn), thr))
    return [(r, True) for r in sp] + [(r, False) for r in sn]

def read_scans(bags, lidar, need, tol):
    """need[robot] = sorted array of stamps. Returns {(robot, stamp): points}."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    from cslam.lidar_pr.icp_utils import ros_pointcloud_to_points
    got = {}
    for robot, bag in bags.items():
        tg = np.array(sorted(need.get(robot, [])))
        if len(tg) == 0: continue
        best = np.full(len(tg), np.inf); pts = [None] * len(tg)
        storage = 'mcap' if os.path.isdir(bag) and any(f.endswith('.mcap') for f in os.listdir(bag)) else 'sqlite3'
        r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=storage), rosbag2_py.ConverterOptions('', ''))
        types = {t.name: t.type for t in r.get_all_topics_and_types()}
        if lidar not in types: sys.exit('topic %s not in %s' % (lidar, bag))
        r.set_filter(rosbag2_py.StorageFilter(topics=[lidar])); cls = get_message(types[lidar])
        while r.has_next():
            _, data, _ = r.read_next(); m = deserialize_message(data, cls); t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            i = np.searchsorted(tg, t); c = [j for j in (i - 1, i) if 0 <= j < len(tg)]
            if not c: continue
            j = min(c, key=lambda j: abs(tg[j] - t)); dt = abs(tg[j] - t)
            if dt <= tol and dt < best[j]: pts[j] = np.asarray(ros_pointcloud_to_points(m), np.float64)[:, :3]; best[j] = dt
        for j, t in enumerate(tg):
            if pts[j] is not None: got[(robot, float(t))] = pts[j]
        print('robot %d: %d of %d scans found' % (robot, sum(p is not None for p in pts), len(tg)), flush=True)
    return got

# ---------- study ----------
PAIRROWS = []
def study(pairs, scans, a):
    reg = get_reg(a.min_inliers)
    variants = [(0.5, 'f32'), (0.5, 'q')] + ([(0.5, 'rep'), (0.5, 'sort'), (0.5, 'jit')] if a.diag else []) + [(v, 'q') for v in a.voxels if v != 0.5]   # stock, stock quantised, coarser voxels quantised
    res = {k: dict(bytes=[], valid_pos=[], agree=[], valid_neg=[], t=[]) for k in variants}
    stock = {}
    for pi, (p, is_true) in enumerate(pairs):
        sq, sb = p['_sq'], p['_sb']
        if sq is None or sb is None: continue
        for (v, m) in [(0.5, 'f32')] + [x for x in variants if x != (0.5, 'f32')]:
            local = voxel_down(sb, v)
            sent, nbytes = encode(voxel_down(sq, v), m, a.q)
            t0 = time.perf_counter()
            try: ok, T = reg(pcd(local), pcd(sent), v)
            except Exception as e: ok, T = False, np.eye(4)
            dt = time.perf_counter() - t0
            R = res[(v, m)]; R['bytes'].append(nbytes); R['t'].append(dt)
            if (v, m) == (0.5, 'f32'):
                stock[pi] = (ok, T)
                PAIRROWS.append(dict(pair=pi, is_true=int(is_true), ok=int(ok), s_lidar=p.get('s', ''), gps_dist_m=p.get('d', ''), npts_q=len(sent), npts_b=len(local), bytes=nbytes))
            if is_true:
                R['valid_pos'].append(ok)
                if stock[pi][0]:
                    dtm, drt = pose_diff(stock[pi][1], T) if ok else (np.inf, np.inf)
                    R['agree'].append(ok and dtm < 0.5 and drt < 2.0)
            else:
                R['valid_neg'].append(ok)
        if (pi + 1) % 10 == 0: print('  pair %d / %d' % (pi + 1, len(pairs)), flush=True)
    rows = []
    for (v, m), R in res.items():
        if not R['bytes']: continue
        mb = float(np.mean(R['bytes']))
        rows.append(dict(voxel=v, payload={'f32': 'float32', 'rep': 'float32 (repeat)', 'sort': 'float32 sorted', 'jit': 'float32 +3mm noise'}.get(m, 'quantised+zlib'), bytes_per_cloud=mb,
                         valid_true=float(np.mean(R['valid_pos'])) if R['valid_pos'] else float('nan'),
                         agree_with_stock=float(np.mean(R['agree'])) if R['agree'] else float('nan'),
                         false_accept=float(np.mean(R['valid_neg'])) if R['valid_neg'] else float('nan'),
                         sec_per_registration=float(np.mean(R['t'])),
                         verification_MB=a.registrations * mb / 1e6,
                         total_MB_desc4800=(a.registrations * mb + a.keyframes * 4800) / 1e6,
                         total_MB_desc300=(a.registrations * mb + a.keyframes * 300) / 1e6))
    return rows, _REG['name']

def synthetic(a):
    """Synthetic scenes: random walls/poles; true pair = same scene seen from a pose shifted by a few metres and a few degrees."""
    rng = np.random.default_rng(1)
    def scene(seed):
        r = np.random.default_rng(seed); P = []
        for _ in range(30):
            c = r.uniform(-40, 40, 2); th = r.uniform(0, np.pi); L = r.uniform(5, 25)
            t = r.uniform(0, L, 600); P.append(np.c_[c[0] + t * np.cos(th), c[1] + t * np.sin(th), r.uniform(0, 4, 600)])
        for _ in range(40):
            c = r.uniform(-40, 40, 2); P.append(np.c_[c[0] + r.normal(0, .15, 150), c[1] + r.normal(0, .15, 150), r.uniform(0, 5, 150)])
        g = r.uniform(-45, 45, (4000, 2)); P.append(np.c_[g, r.normal(-0.5, .03, 4000)])
        return np.vstack(P)
    from scipy.spatial.transform import Rotation as R
    pairs = []
    for i in range(a.n):
        S = scene(100 + i); ang = np.radians(rng.uniform(-10, 10)); t = rng.uniform(-3, 3, 2)
        Rm = R.from_euler('z', ang).as_matrix(); sb = S + rng.normal(0, 0.02, S.shape)
        sq = (S - np.r_[t, 0]) @ Rm + rng.normal(0, 0.02, S.shape)
        pairs.append(({'_sq': sq, '_sb': sb}, True))
        pairs.append(({'_sq': scene(900 + i), '_sb': sb}, False))
    return pairs

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--feat'); ap.add_argument('--cand'); ap.add_argument('--bags'); ap.add_argument('--lidar')
    ap.add_argument('--n', type=int, default=40); ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--pos-m', type=float, default=5.0); ap.add_argument('--neg-m', type=float, default=30.0)
    ap.add_argument('--min-inliers', type=int, default=60); ap.add_argument('--tol', type=float, default=0.06)
    ap.add_argument('--voxels', default=','.join(str(v) for v in VOXELS))
    ap.add_argument('--registrations', type=int, default=177); ap.add_argument('--keyframes', type=int, default=2672)
    ap.add_argument('--q', type=float, default=0.1, help='quantisation step in m for the compressed variants')
    ap.add_argument('--diag', action='store_true', help='add repeat / sorted / 3 mm-noise stock variants')
    ap.add_argument('--out', default='payload_results'); ap.add_argument('--synthetic', action='store_true')
    a = ap.parse_args(); a.voxels = [float(x) for x in a.voxels.split(',')]
    os.makedirs(a.out, exist_ok=True)
    if a.synthetic:
        a.n = min(a.n, 2); a.voxels = [0.5, 1.0, 2.0]; pairs = synthetic(a)
        for p, _ in pairs: p['_sq'], p['_sb'] = p['_sq'], p['_sb']
    else:
        for k in ('feat', 'cand', 'bags', 'lidar'):
            if getattr(a, k) is None: ap.error('--%s is required' % k)
        bags = {int(x.split('=')[0]): x.split('=', 1)[1] for x in a.bags.split(',')}
        ids = load_ids(a.feat); pairs = pick_pairs(a.cand, a.n, a.pos_m, a.neg_m, a.seed)
        need = {}
        def stamp(robot, kf):
            i = np.flatnonzero(ids[robot][0] == int(kf))
            return float(ids[robot][1][i[0]]) if len(i) else None
        for p, _ in pairs:
            p['_tq'], p['_tb'] = stamp(int(p['q_robot']), p['q_kf']), stamp(int(p['bank_robot']), p['bank_kf'])
            for rob, t in ((int(p['q_robot']), p['_tq']), (int(p['bank_robot']), p['_tb'])):
                if t is not None: need.setdefault(rob, set()).add(t)
        scans = read_scans(bags, a.lidar, need, a.tol)
        for p, _ in pairs:
            p['_sq'] = scans.get((int(p['q_robot']), p['_tq'])); p['_sb'] = scans.get((int(p['bank_robot']), p['_tb']))
    rows, name = study(pairs, None, a)
    print('\nregistration backend:', name)
    print('pairs: %d true, %d false;  min inliers %d;  estimate uses %d registrations and %d keyframes' %
          (sum(t for _, t in pairs), sum(not t for _, t in pairs), a.min_inliers, a.registrations, a.keyframes))
    print('\n%-6s %-15s %10s %10s %10s %12s %9s %12s %12s' % ('voxel', 'payload', 'B/cloud', 'true ok', 'agree', 'false accept', 's/reg', 'verif MB', 'total MB*'))
    for r in rows:
        print('%-6.2f %-15s %10.0f %10.2f %10.2f %12.2f %9.2f %12.2f %12.2f' % (r['voxel'], r['payload'], r['bytes_per_cloud'], r['valid_true'],
              r['agree_with_stock'], r['false_accept'], r['sec_per_registration'], r['verification_MB'], r['total_MB_desc300']))
    print('* total with 300 B descriptors (2-bit); with float32 descriptors add %.1f MB instead of %.2f MB' % (a.keyframes * 4800 / 1e6, a.keyframes * 300 / 1e6))
    json.dump(dict(backend=name, rows=rows), open(os.path.join(a.out, 'payload_results.json'), 'w'), indent=1)
    with open(os.path.join(a.out, 'payload_table.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    if PAIRROWS:
        with open(os.path.join(a.out, 'pairs_stock.csv'), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(PAIRROWS[0])); w.writeheader(); w.writerows(PAIRROWS)
    print('\nwrote %s/payload_table.csv, pairs_stock.csv and payload_results.json' % a.out)

if __name__ == '__main__':
    main()
