"""Vectorised ScanContext similarity, equal to cslam's scancontext_utils.distance_sc.

cslam's distance_sc loops 60 x 60 columns in Python per pair (about 10 ms). All-pairs analysis
over thousands of keyframes needs a vectorised version. sim(a, b) = max over yaw shifts of the
mean cosine similarity of the columns where both columns are non-zero (cslam: skip a column
when either is all zero).
"""
import numpy as np

SHAPE = (20, 60)


def ptcloud2sc(points, shape=SHAPE, max_length=80.0):
    """ScanContext of an (N,3+) point array; same binning as cslam's ptcloud2sc, vectorised."""
    nr, ns = shape
    pts = points[:, :3].astype(np.float64)
    pts = pts[~np.isnan(pts).any(axis=1)]
    x, y = pts[:, 0].copy(), pts[:, 1].copy()
    x[x == 0.0] = 0.001
    y[y == 0.0] = 0.001
    theta = np.degrees(np.arctan2(y, x)) % 360.0
    r = np.hypot(x, y)
    ir = np.minimum((r // (max_length / nr)).astype(int), nr - 1)
    isec = np.minimum((theta // (360.0 / ns)).astype(int), ns - 1)
    h = pts[:, 2] + 2.0
    sc = np.zeros(shape)
    np.maximum.at(sc, (ir, isec), h)
    # cslam starts from zeros and keeps the max of the heights stored, so cells with only
    # negative heights stay at 0 there as well: np.maximum.at on zeros gives the same result.
    return sc


def ring_key(sc):
    return sc.mean(axis=1)


def _unit_cols(sc):
    n = np.linalg.norm(sc, axis=0)
    ok = n > 0
    u = np.zeros_like(sc)
    u[:, ok] = sc[:, ok] / n[ok]
    return u, ok


def sc_similarity(sc1, sc2):
    """Similarity in [-1, 1] between two ScanContexts (cslam: 1 - distance_sc)."""
    u1, ok1 = _unit_cols(sc1)
    u2, ok2 = _unit_cols(sc2)
    ns = sc1.shape[1]
    best = -np.inf
    for s in range(1, ns + 1):  # cslam rolls by one before each comparison
        u1s = np.roll(u1, s, axis=1)
        ok1s = np.roll(ok1, s)
        both = ok1s & ok2
        k = both.sum()
        sim = 0.0 if k == 0 else float((u1s[:, both] * u2[:, both]).sum() / k)
        best = max(best, sim)
    return best


def sc_similarity_many(query, bank):
    """Similarity of one ScanContext against many (M,20,60); returns (M,)."""
    return np.array([sc_similarity(query, b) for b in bank])


def search_best(query, bank, rks, num_candidates=10):
    """cslam ScanContextMatching.search: ring-key KD top-k, then best ScanContext similarity.

    Returns (index into bank, similarity)."""
    from scipy.spatial import cKDTree
    k = min(num_candidates, len(bank))
    _, idx = cKDTree(rks).query(ring_key(query), k=k)
    idx = np.atleast_1d(idx)
    sims = [sc_similarity(query, bank[i]) for i in idx]
    j = int(np.argmax(sims))
    return int(idx[j]), float(sims[j])
