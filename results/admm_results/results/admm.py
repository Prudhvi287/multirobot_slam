"""Offline consensus ADMM pose-graph optimisation on Swarm-SLAM graphs.
Each robot owns its poses. For an inter-robot edge (a in robot i, b in robot j), robot i keeps a local copy c_b of
j's pose and the consensus constraint c_b = x_b is enforced with scaled-dual ADMM (penalty rho). Penalty terms are
tangent-space priors. Only the separator poses (c_b, x_b+dual) cross the network: 2*48 B per separator pose per iter."""
import sys, time
import numpy as np, gtsam
sys.path.insert(0, __import__('os').path.dirname(__import__('os').path.abspath(__file__)))
import common as C
SIG = np.array([0.01]*3 + [0.1]*3)
def P(v): return gtsam.Pose3(gtsam.Rot3.Quaternion(v[6], v[3], v[4], v[5]), np.array(v[:3]))
NM = lambda s: gtsam.noiseModel.Diagonal.Sigmas(np.asarray(s, float))
exp6 = lambda v: gtsam.Pose3.Expmap(np.asarray(v, float))
log6 = lambda p: gtsam.Pose3.Logmap(p)
CK = lambda b: (1 << 62) + b

def load(snap):
    V, E, rno, per, gps = C.load_run(snap)
    Vi, _, _, _ = C.parse_g2o(snap + '/initial_global_pose_graph.g2o')
    own = {v: r for r in per for v in per[r]}
    return V, E, per, own, gps, Vi

def frame_init(Vi, E, per, own):
    """Common frame from the (pre-merge) per-robot odometry + inter-robot measurements (BFS over robots)."""
    X = {v: P(Vi[v]) for v in Vi}
    T = {0: gtsam.Pose3()}; todo = [0]
    while todo:
        r = todo.pop(0)
        for a, b, m, _ in E:
            for (u, w, Z) in ((a, b, P(m)), (b, a, P(m).inverse())):
                if own[u] == r and own[w] not in T:
                    s = own[w]; T[s] = T[r].compose(X[u]).compose(Z).compose(X[w].inverse()); todo.append(s)
    return {v: T[own[v]].compose(X[v]) for v in X}

def graph(E):
    g = gtsam.NonlinearFactorGraph()
    for a, b, m, _ in E: g.add(gtsam.BetweenFactorPose3(a, b, P(m), NM(SIG)))
    return g
def tovals(d):
    v = gtsam.Values()
    for k in d: v.insert(k, d[k])
    return v
def cost(E, poses): return graph(E).error(tovals(poses))

def central(E, init, first, iters=200):
    g = graph(E); g.add(gtsam.PriorFactorPose3(first, init[first], NM([1e-6]*6)))
    p = gtsam.LevenbergMarquardtParams(); p.setMaxIterations(iters)
    r = gtsam.LevenbergMarquardtOptimizer(g, tovals(init), p).optimize()
    return {k: r.atPose3(k) for k in init}

def admm(E, per, own, init, first, rho, iters, local_iters=3, log=0, ref=None, damp=1.0):
    robots = sorted(per)
    intra = {r: [] for r in robots}; inter = []
    for a, b, m, _ in E:
        if own[a] == own[b]: intra[own[a]].append((a, b, m))
        else: inter.append((own[a], a, b, m))
    x = dict(init); c = {(i, b): init[b] for i, a, b, m in inter}
    lam = {k: np.zeros(6) for k in c}
    pen = NM(SIG / np.sqrt(rho))   # penalty metric = edge information, scaled by rho
    nsep = len(c); hist = []
    for k in range(iters):
        xn, cn = dict(x), dict(c)
        for r in robots:
            g = gtsam.NonlinearFactorGraph(); vals = gtsam.Values()
            for v in per[r]: vals.insert(v, x[v])
            for a, b, m in intra[r]: g.add(gtsam.BetweenFactorPose3(a, b, P(m), NM(SIG)))
            if own[first] == r: g.add(gtsam.PriorFactorPose3(first, init[first], NM([1e-6]*6)))
            for i, a, b, m in inter:
                if i == r:
                    if not vals.exists(CK(b)): vals.insert(CK(b), c[(r, b)])
                    g.add(gtsam.BetweenFactorPose3(a, CK(b), P(m), NM(SIG)))
                    g.add(gtsam.PriorFactorPose3(CK(b), x[b].compose(exp6(-lam[(r, b)])), pen))
                if own[b] == r:
                    g.add(gtsam.PriorFactorPose3(b, c[(i, b)].compose(exp6(lam[(i, b)])), pen))
            p = gtsam.LevenbergMarquardtParams(); p.setMaxIterations(local_iters)
            res = gtsam.LevenbergMarquardtOptimizer(g, vals, p).optimize()
            for v in per[r]: xn[v] = res.atPose3(v)
            for i, a, b, m in inter:
                if i == r: cn[(r, b)] = res.atPose3(CK(b))
        x, c = xn, cn
        rs = []
        for (i, b) in c:
            d = log6(x[b].inverse().compose(c[(i, b)])); lam[(i, b)] = lam[(i, b)] + damp*d; rs.append(np.linalg.norm(d))
        h = dict(it=k+1, cost=cost(E, x), resid=float(max(rs)) if rs else 0.0, bytes=2*48*nsep*(k+1))
        if ref is not None: h['dpose'] = float(np.sqrt(np.mean([np.sum((x[v].translation()-ref[v].translation())**2) for v in x])))
        hist.append(h)
        if log and (k+1) % log == 0: print({a: (round(b, 4) if isinstance(b, float) else b) for a, b in h.items()}, flush=True)
    return x, hist
