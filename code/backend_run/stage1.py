"""Phase 1: starting points for the full pose-graph solve, including DiSCo-SLAM's Stage 1 transform graph.

A start is a dict {vertex id: Pose3} that places every robot in robot 0's frame, i.e. one rigid transform
T_g,r per robot applied to that robot's local (pre-merge) poses:  start[v] = T[own[v]] * init[v].

 start_chain(ds, closures)        first closure found for each robot (BFS). Baseline A (used so far).
 start_last(ds, closures)         transform from the LAST closure per robot (what DiSCo's code does,
                                  mapFusion.cpp: initial.insert(0, pose_1 * pose_0.inverse())). Baseline B.
 start_stage1(ds, closures, ...)  Stage 1 of DiSCo-SLAM (paper Eqs. 12-16): ONE SE(3) variable per robot, one
                                  factor per inter-robot closure, solved with LM (robust=False) or GNC-TLS
                                  (robust=True, our proposal).

Closure c = (a, b, z): vertex a (robot i), vertex b (robot j), z = measured pose of b seen from a.
Global pose of a = T_i x_a and of b = T_j x_b = T_i x_a z   =>   T_i^-1 T_j = x_a z x_b^-1   (the factor measurement).
"""
import sys; sys.path.insert(0, __import__('os').path.dirname(__import__('os').path.abspath(__file__)))
import numpy as np, gtsam
from harness import NM, SIG

def _bfs(ds, closures):
    T = {0: gtsam.Pose3()}; todo = [0]
    while todo:
        r = todo.pop(0)
        for a, b, m in closures:
            for (u, w, Z) in ((a, b, m), (b, a, m.inverse())):
                if ds.own[u] == r and ds.own[w] not in T:
                    s = ds.own[w]; T[s] = T[r].compose(ds.init[u]).compose(Z).compose(ds.init[w].inverse()); todo.append(s)
    return T

def _apply(ds, T):
    return {v: (T.get(ds.own[v], gtsam.Pose3())).compose(ds.init[v]) for v in ds.init}

def start_chain(ds, closures): return _apply(ds, _bfs(ds, closures))
def start_last(ds, closures):  return _apply(ds, _bfs(ds, list(reversed(closures))))

def start_stage1(ds, closures, robust=False, time_cov=False, return_weights=False):
    R = sorted(ds.per)
    T0 = _bfs(ds, closures)                       # initial guess for the small solve
    g = gtsam.NonlinearFactorGraph(); init = gtsam.Values()
    for r in R: init.insert(r, T0.get(r, gtsam.Pose3()))
    g.add(gtsam.PriorFactorPose3(0, gtsam.Pose3(), NM([1e-6]*6)))
    n = max(len(v) for v in ds.per.values())
    for a, b, z in closures:
        i, j = ds.own[a], ds.own[b]
        meas = ds.init[a].compose(z).compose(ds.init[b].inverse())
        sig = SIG * (np.sqrt(1.0 + (ds.idx[a] + ds.idx[b]) / n) if time_cov else 1.0)
        g.add(gtsam.BetweenFactorPose3(i, j, meas, NM(sig)))
    if robust and len(closures) > 1:
        lm = gtsam.LevenbergMarquardtParams(); gp = gtsam.GncLMParams(lm)
        gp.setKnownInliers([0])                    # factor 0 is the prior
        opt = gtsam.GncLMOptimizer(g, init, gp); res = opt.optimize(); w = list(opt.getWeights())[1:]
    else:
        res = gtsam.LevenbergMarquardtOptimizer(g, init).optimize(); w = None
    T = {r: res.atPose3(r) for r in R}
    s = _apply(ds, T)
    return (s, w) if return_weights else s
