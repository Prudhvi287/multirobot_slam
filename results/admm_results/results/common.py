import csv, glob, os, json
import numpy as np
R = '/tmp/claude-0/-home-claude/3bef416b-333c-53a7-897b-f99c151cb4b3/scratchpad/res/x/results/results'
RUN3 = R + '/05-11-2026_19-46-36_experiment_robot_0'
SNAP3 = RUN3 + '/05-11-2026_19-59-28'
RUN2 = R + '/05-11-2026_17-44-37_experiment_robot_0'
SNAP2 = RUN2 + '/05-11-2026_18-10-58'
OUT = '/tmp/claude-0/-home-claude/3bef416b-333c-53a7-897b-f99c151cb4b3/scratchpad/rep/out'
os.makedirs(OUT, exist_ok=True)
LOW = (1 << 48) - 1
COL = {0: '#d62728', 1: '#2ca02c', 2: '#1f77b4'}
NAME = {0: 'r0 (ground-01)', 1: 'r1 (ground-04)', 2: 'r2 (ground-05)'}

def quat_to_rot(x, y, z, w):
    n = x*x+y*y+z*z+w*w; s = 2.0/n
    xx, yy, zz = x*x*s, y*y*s, z*z*s; xy, xz, yz = x*y*s, x*z*s, y*z*s
    wx, wy, wz = w*x*s, w*y*s, w*z*s
    return np.array([[1-yy-zz, xy-wz, xz+wy],[xy+wz, 1-xx-zz, yz-wx],[xz-wy, yz+wx, 1-xx-yy]])

def parse_g2o(path):
    verts, edges = {}, []
    for line in open(path):
        t = line.split()
        if not t: continue
        if t[0].startswith('VERTEX_SE3'):
            verts[int(t[1])] = [float(v) for v in t[2:9]]
        elif t[0].startswith('EDGE_SE3'):
            edges.append((int(t[1]), int(t[2]), [float(v) for v in t[3:10]], [float(v) for v in t[10:31]]))
    ids = sorted({v >> 48 for v in verts})
    rno = {rid: i for i, rid in enumerate(ids)}
    per = {i: [] for i in rno.values()}
    for vid in sorted(verts, key=lambda v: (v >> 48, v & LOW)):
        per[rno[vid >> 48]].append(vid)
    return verts, edges, rno, per

def read_gps(path):
    rows = list(csv.DictReader(open(path)))
    return (np.array([int(r['vertice_id']) for r in rows]),
            np.array([[float(r['latitude']), float(r['longitude']), float(r['altitude'])] for r in rows]))

def to_enu(ll, ref):
    Rr = 6378137.0
    lat0, lon0 = np.radians(ref[0]), np.radians(ref[1])
    x = Rr*(np.radians(ll[:,1])-lon0)*np.cos(lat0)
    y = Rr*(np.radians(ll[:,0])-lat0)
    return np.c_[x, y, ll[:,2]-ref[2]]

def umeyama(src, dst, dof=6):
    """rigid alignment of src onto dst. dof=6 -> SE(3); dof=3 -> SE(2) on xy only (z kept as offset)."""
    if dof == 3:
        s2, d2 = src[:, :2], dst[:, :2]
        mu_s, mu_d = s2.mean(0), d2.mean(0)
        H = (s2-mu_s).T @ (d2-mu_d)
        U, _, Vt = np.linalg.svd(H); D = np.diag([1, np.sign(np.linalg.det(Vt.T @ U.T))])
        Rm = Vt.T @ D @ U.T
        out = (Rm @ (s2-mu_s).T).T + mu_d
        return out
    mu_s, mu_d = src.mean(0), dst.mean(0)
    H = (src-mu_s).T @ (dst-mu_d)
    U, _, Vt = np.linalg.svd(H); D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    Rm = Vt.T @ D @ U.T
    return (Rm @ (src-mu_s).T).T + mu_d

def ate(est, gt, dof=6):
    al = umeyama(est, gt, dof)
    d = al - (gt if dof == 6 else gt[:, :2])
    e = np.linalg.norm(d, axis=1)
    return float(np.sqrt((e**2).mean())), e, al

def load_run(snap):
    verts, edges, rno, per = parse_g2o(snap + '/optimized_global_pose_graph.g2o')
    gps = {}
    for f in sorted(glob.glob(snap + '/gps_robot_*.csv')):
        r = int(f.split('gps_robot_')[1].split('.')[0]); gps[r] = read_gps(f)
    return verts, edges, rno, per, gps
