"""Phase 0 harness: load a saved Swarm-SLAM run into one structure and define the shared metrics.

Dataset fields
  per[r]      list of vertex ids of robot r, in keyframe order
  own[v]      robot index of vertex v
  odom        edges (a, b, meas) between consecutive keyframes of one robot
  intra       intra-robot loop closures
  inter       inter-robot loop closures (the ones the back-end must align frames with)
  init[v]     pre-merge pose of v, in its own robot's local frame (initial_global_pose_graph.g2o)
  gps[v]      GPS position of v in one common ENU frame (metres), only for vertices that have a fix
Rules defined here (used by every experiment)
  true closure : the GPS distance between the two endpoints is below TRUE_M metres
  joint ATE    : RMS position error of all robots against GPS after ONE rigid alignment (3D Umeyama)
"""
import sys, glob
import numpy as np, gtsam
sys.path.insert(0, __import__('os').path.dirname(__import__('os').path.abspath(__file__)))
import common as C

TRUE_M = 3.0
SIG = np.array([0.01]*3 + [0.1]*3)       # edge sigmas used by Swarm-SLAM (rot 0.01, trans 0.1)
LOW = (1 << 48) - 1

def P(v): return gtsam.Pose3(gtsam.Rot3.Quaternion(v[6], v[3], v[4], v[5]), np.array(v[:3]))
NM = lambda s: gtsam.noiseModel.Diagonal.Sigmas(np.asarray(s, float))

class Dataset:
    def __init__(self, name, snap):
        self.name = name
        V, E, rno, per, gps = C.load_run(snap)
        Vi, _, _, _ = C.parse_g2o(snap + '/initial_global_pose_graph.g2o')
        self.per, self.opt, self.init = per, V, {v: P(Vi[v]) for v in Vi}
        self.own = {v: r for r in per for v in per[r]}
        self.idx = {v: i for r in per for i, v in enumerate(per[r])}
        self.odom, self.intra, self.inter = [], [], []
        for a, b, m, _ in E:
            if self.own[a] != self.own[b]: self.inter.append((a, b, P(m)))
            elif abs(self.idx[a] - self.idx[b]) == 1: self.odom.append((a, b, P(m)))
            else: self.intra.append((a, b, P(m)))
        # GPS in a common ENU frame. GPS rows are per-robot keyframe indices (row i = i-th keyframe of that
        # robot), so they are mapped to graph vertex ids through per[r]. Rows with lat=lon=0 mean "no fix".
        ref = None; self.gps = {}
        for rid in sorted(gps):
            r = rno.get(ord('A') + rid)
            if r is None or r not in per: continue
            ids, ll = gps[rid]
            ok = (np.abs(ll[:, 0]) > 1e-6) & (np.abs(ll[:, 1]) > 1e-6)
            if ref is None and ok.any(): ref = ll[ok][0]
            enu = C.to_enu(ll, ref)
            for i, v in enumerate(per[r]):
                if i < len(ok) and ok[i]: self.gps[v] = enu[i]
        self.first = per[0][0]

    @property
    def all_edges(self): return self.odom + self.intra + self.inter
    def graph(self, edges=None):
        g = gtsam.NonlinearFactorGraph()
        for a, b, m in (self.all_edges if edges is None else edges):
            g.add(gtsam.BetweenFactorPose3(a, b, m, NM(SIG)))
        return g
    def cost(self, poses, edges=None):
        v = gtsam.Values()
        for k in poses: v.insert(k, poses[k])
        return self.graph(edges).error(v)

    def closure_gps_dist(self, a, b):
        return float(np.linalg.norm(self.gps[a] - self.gps[b])) if a in self.gps and b in self.gps else None
    def inter_labels(self):
        """per inter-robot closure: (a, b, gps distance or None, is_true or None)"""
        out = []
        for a, b, m in self.inter:
            d = self.closure_gps_dist(a, b)
            out.append((a, b, d, None if d is None else d < TRUE_M))
        return out

    def joint_ate(self, poses):
        """3D RMS error vs GPS, one rigid transform for all robots. Also returns per-robot values."""
        vs = [v for v in self.gps if v in poses]
        if len(vs) < 3: return float('nan'), len(vs)     # too few GPS-tagged poses (first snapshots of a run)
        if len(vs) < 3: return float('nan'), len(vs)     # too few GPS-tagged poses (first snapshots of a run)
        if len(vs) < 3: return float('nan'), len(vs)     # too few GPS-tagged poses (first snapshots of a run)
        if len(vs) < 3: return float('nan'), len(vs)     # too few GPS-tagged poses (first snapshots of a run)
        if len(vs) < 3: return float('nan'), len(vs)     # too few GPS-tagged poses (first snapshots of a run)
        if len(vs) < 3: return float('nan'), len(vs)     # too few GPS-tagged poses (first snapshots of a run)
        est = np.array([poses[v].translation() for v in vs]); gt = np.array([self.gps[v] for v in vs])
        rms, e, _ = C.ate(est, gt, 6)
        return rms, len(vs)

def chain_init(ds):
    """BASELINE start A ('chain'): place robots in robot 0's frame by walking the inter-robot closures (BFS),
    using the FIRST closure found for each robot. This is what the ADMM experiment used."""
    T = {0: gtsam.Pose3()}; todo = [0]
    while todo:
        r = todo.pop(0)
        for a, b, m in ds.inter:
            for (u, w, Z) in ((a, b, m), (b, a, m.inverse())):
                if ds.own[u] == r and ds.own[w] not in T:
                    s = ds.own[w]; T[s] = T[r].compose(ds.init[u]).compose(Z).compose(ds.init[w].inverse()); todo.append(s)
    return {v: T[ds.own[v]].compose(ds.init[v]) for v in ds.init}

def solve_lm(ds, start, iters=200, edges=None):
    g = ds.graph(edges); g.add(gtsam.PriorFactorPose3(ds.first, start[ds.first], NM([1e-6]*6)))
    v = gtsam.Values()
    for k in start: v.insert(k, start[k])
    p = gtsam.LevenbergMarquardtParams(); p.setMaxIterations(iters)
    opt = gtsam.LevenbergMarquardtOptimizer(g, v, p); r = opt.optimize()
    return {k: r.atPose3(k) for k in start}, opt.iterations()

def solve_gnc(ds, start, edges=None, inter_only=True, max_iters=100):
    """Robust solve with GNC + truncated least squares (as in Swarm-SLAM). By default only inter-robot
    edges may be down-weighted (known weights for odometry / intra loops)."""
    E = ds.all_edges if edges is None else edges
    g = ds.graph(E); g.add(gtsam.PriorFactorPose3(ds.first, start[ds.first], NM([1e-6]*6)))
    v = gtsam.Values()
    for k in start: v.insert(k, start[k])
    lm = gtsam.LevenbergMarquardtParams(); lm.setMaxIterations(50)
    gp = gtsam.GncLMParams(lm); gp.setMaxIterations(max_iters)
    if inter_only:
        known = [i for i, (a, b, m) in enumerate(E) if ds.own[a] == ds.own[b]]
        gp.setKnownInliers(known)
    opt = gtsam.GncLMOptimizer(g, v, gp); r = opt.optimize()
    w = opt.getWeights()
    return {k: r.atPose3(k) for k in start}, w, E
