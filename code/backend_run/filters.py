"""Phase 2: closure filters. Each takes (ds, closures) and returns a boolean keep-mask over `closures`.

pcm_filter(ds, closures, eps)      DiSCo-SLAM incremental PCM, re-implemented from mapFusion.cpp and paper Eq. 20.
    Closures between the same robot pair (a in robot i, b in robot j, i<j) are compared pairwise. For closures
    c1=(a1,b1,z1), c2=(a2,b2,z2) the residual is  | Log( x_a2^-1... ) |:
        r = || Log( (x_a2^-1 x_a1) z1 (x_b1^-1 x_b2) z2^-1 ) ||_2     (rotation in rad and translation in m mixed,
    as in residualPCM with intensity 1), consistent if r < eps. The kept set is the maximum clique of the
    consistency graph (exact, networkx). A robot pair with a single closure keeps it (no basis to reject).
    Poses x are the robots' local pre-merge poses, as in DiSCo. Used with eps = 5 (paper), 20, 100 (repo configs).
s1_gnc_filter(ds, closures, scale)  OUR consensus filter: robust Stage-1 transform graph (stage1.start_stage1 with GNC-TLS);
    closure kept if its GNC weight > 0.5. The edge sigmas of the transform graph are inflated by `scale`
    (translation 0.1*scale m, rotation 0.01*scale rad capped at 0.3) because odometry drift makes closures
    disagree by metres; this is the one tunable parameter and is reported as a sensitivity.
"""
import sys; sys.path.insert(0, __import__('os').path.dirname(__import__('os').path.abspath(__file__)))
import numpy as np, gtsam, networkx as nx
from harness import NM

def _orient(ds, c):
    a, b, z = c
    return (a, b, z) if ds.own[a] < ds.own[b] else (b, a, z.inverse())

def _resid(ds, c1, c2):
    _, a1, b1, z1 = c1; _, a2, b2, z2 = c2
    inner_a = ds.init[a2].between(ds.init[a1]); inner_b = ds.init[b1].between(ds.init[b2])
    return float(np.linalg.norm(gtsam.Pose3.Logmap(inner_a.compose(z1).compose(inner_b).compose(z2.inverse()))))

def pcm_filter(ds, closures, eps, sym=False):
    """sym=False: residual of the pair in list order (the original DiSCo-style test, order dependent; used by phases 1-4).
    sym=True: a pair is consistent if the smaller of the two residuals (both orders) is below eps (order independent)."""
    keep = np.zeros(len(closures), bool); groups = {}
    for idx, c in enumerate(closures):
        a, b, z = _orient(ds, c); groups.setdefault((ds.own[a], ds.own[b]), []).append((idx, a, b, z))
    for g in groups.values():
        G = nx.Graph(); G.add_nodes_from(range(len(g)))
        for i in range(len(g)):
            for j in range(i + 1, len(g)):
                r = _resid(ds, g[i], g[j])
                if sym: r = min(r, _resid(ds, g[j], g[i]))
                if r < eps: G.add_edge(i, j)
        best = max(nx.find_cliques(G), key=len)
        for i in best: keep[g[i][0]] = True
    return keep

def s1_gnc_filter(ds, closures, scale):
    R = sorted(ds.per)
    from stage1 import _bfs
    T0 = _bfs(ds, closures)
    g = gtsam.NonlinearFactorGraph(); init = gtsam.Values()
    for r in R: init.insert(r, T0.get(r, gtsam.Pose3()))
    g.add(gtsam.PriorFactorPose3(0, gtsam.Pose3(), NM([1e-6] * 6)))
    sig = np.array([min(0.01 * scale, 0.3)] * 3 + [0.1 * scale] * 3)
    for a, b, z in closures:
        g.add(gtsam.BetweenFactorPose3(ds.own[a], ds.own[b], ds.init[a].compose(z).compose(ds.init[b].inverse()), NM(sig)))
    if len(closures) < 2: return np.ones(len(closures), bool)
    lm = gtsam.LevenbergMarquardtParams(); gp = gtsam.GncLMParams(lm); gp.setKnownInliers([0])
    opt = gtsam.GncLMOptimizer(g, init, gp); opt.optimize()
    return np.array([w > 0.5 for w in list(opt.getWeights())[1:]])
