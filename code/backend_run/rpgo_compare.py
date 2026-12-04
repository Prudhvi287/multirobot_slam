"""Four-solver comparison on the SAME fake-closure scenarios as hard_tests.py (env RPGO_BIN, RPGO_LD).
Usage: python3 rpgo_compare.py <snapshot_dir> <trials> <k list> [scenarios]"""
import sys, os, json, random, subprocess, shutil, statistics as S
HERE = os.path.dirname(os.path.abspath(__file__)); src = open(HERE + '/hard_tests.py').read()
exec(compile(src[:src.index("print(f'snapshot")], 'hard_tests_prefix', 'exec'))
RPGO = os.environ['RPGO_BIN']; env = dict(os.environ, LD_LIBRARY_PATH=os.environ.get('RPGO_LD', '') + ':' + os.environ.get('LD_LIBRARY_PATH', ''))
W40 = gtsam.Pose3(gtsam.Rot3.Rz(np.deg2rad(30)), np.array([40., 10., 0.]))
_make = make
def make(sc, k, rng):
    if sc == 'agree40':
        out = []
        for _ in range(k):
            a, b, m = rng.choice(ds.inter); out.append((a, b, m.compose(W40)))
        return out
    if sc == 'agreeT':
        a0, b0, m0 = ds.inter[0]; Tp = ds.init[a0].compose(m0).compose(ds.init[b0].inverse()).compose(W40); out = []
        for _ in range(k):
            a, b, m = rng.choice(ds.inter); out.append((a, b, ds.init[a].inverse().compose(Tp).compose(ds.init[b])))
        return out
    return _make(sc, k, rng)
KEY = lambda v: ((97 + ds.own[v]) << 56) | ds.idx[v]
def back(key):
    r = (key >> 56) - 97; return ds.per[r][key & ((1 << 56) - 1)]
INFO = [100, 0, 0, 0, 0, 0, 100, 0, 0, 0, 0, 100, 0, 0, 0, 10000, 0, 0, 10000, 0, 10000]
def pose_str(p):
    q = p.rotation().toQuaternion(); t = p.translation()
    return ' '.join(repr(float(x)) for x in (t[0], t[1], t[2], q.x(), q.y(), q.z(), q.w()))
def write_g2o(path, cl):
    odom = sorted(ds.odom, key=lambda e: (ds.own[e[0]], ds.idx[min(e[0], e[1], key=lambda v: ds.idx[v])]))
    with open(path, 'w') as f:
        for r in sorted(ds.per):
            for v in ds.per[r]: f.write(f'VERTEX_SE3:QUAT {KEY(v)} {pose_str(ds.init[v])}\n')
        for a, b, z in odom + ds.intra + cl:
            f.write(f'EDGE_SE3:QUAT {KEY(a)} {KEY(b)} {pose_str(z)} ' + ' '.join(map(str, INFO)) + '\n')
def read_result(path):
    poses = {}; inter = []
    for line in open(path):
        p = line.split()
        if p[0] == 'VERTEX_SE3:QUAT':
            x = [float(s) for s in p[2:9]]; poses[back(int(p[1]))] = gtsam.Pose3(gtsam.Rot3.Quaternion(x[6], x[3], x[4], x[5]), np.array(x[:3]))
        elif p[0] == 'EDGE_SE3:QUAT':
            i, j = int(p[1]), int(p[2])
            if (i >> 56) != (j >> 56): inter.append((back(i), back(j), tuple(round(float(s), 2) for s in p[3:6])))
    return poses, inter
CFG = {'rpgo_gnc': ('gnc', 5, .3), 'rpgo_pcmT': ('pcm', 5, .3), 'rpgo_pcmL': ('pcm', 20, 1.0), 'rpgo_pcmL_gnc': ('pcmgnc', 20, 1.0)}
def run_rpgo(name, gpath, tag, labels):
    if os.environ.get('NO_RPGO'): return None, None, None
    mode, pt, pr = CFG[name]; out = f'/tmp/rpgo_{tag}_{name}'; shutil.rmtree(out, ignore_errors=True); os.makedirs(out)
    try:
        subprocess.run([RPGO, gpath, mode, str(pt), str(pr), '9.21', out, 'GNC'], env=env, timeout=300, check=True, capture_output=True)
        poses, inter = read_result(out + '/result.g2o')
        ate = ds.joint_ate(poses)[0]; fk = sum(labels.get(e, False) for e in inter) if mode.startswith('pcm') else None
        rd = (len(ds.inter) - (len(inter) - fk)) if fk is not None else None
        return ate, fk, rd
    except Exception as e:
        print('   rpgo failed:', name, str(e)[:100], flush=True); return None, None, None
print(f'snapshot {snap}: {len(ds.inter)} real closures', flush=True)
rows = []; rng = random.Random(5); SCS2 = (sys.argv[4] if len(sys.argv) > 4 else 'random,agree40,nearfix').split(',')
for sc in SCS2:
    for k in KS:
        for t in range(TR):
            real = list(ds.inter); cl = real + make(sc, k, rng); order = list(range(len(cl))); rng.shuffle(order)
            cl = [cl[i] for i in order]; fake = np.array([order[i] >= len(real) for i in range(len(cl))])
            labels = {(a, b, tuple(round(float(s), 2) for s in z.translation())): bool(f) for (a, b, z), f in zip(cl, fake)}
            row = dict(sc=sc, k=k, t=t); tag = f'{sc}{k}_{t}'
            row['stock'] = ate_of(cl, raw=True)[0]
            keep = pcm(cl, True); row['sym'] = ate_of(cl, keep)[0]; row['sym_fk'] = int((keep & fake).sum()); row['sym_rd'] = int((~keep & ~fake).sum())
            gp = f'/tmp/scn_{tag}.g2o'; write_g2o(gp, cl)
            for nm in CFG:
                a, fk, rd = run_rpgo(nm, gp, tag, labels); row[nm] = a if a is not None else float('nan')
                if fk is not None: row[nm + '_fk'] = fk; row[nm + '_rd'] = rd
            rows.append(row); print(' '.join(f'{x}={y:.1f}' if isinstance(y, float) else f'{x}={y}' for x, y in row.items()), flush=True)
            json.dump(rows, open('rpgo_compare_out.json', 'w'))
M = ['stock', 'sym', 'rpgo_gnc', 'rpgo_pcmT', 'rpgo_pcmL', 'rpgo_pcmL_gnc']
print('\nMEDIAN ATE (m)        ' + ' '.join(m.rjust(13) for m in M) + '   | fakes kept (sym, pcmT, pcmL) | real dropped (sym, pcmT, pcmL)')
for sc in SCS2:
    for k in KS:
        R = [r for r in rows if r['sc'] == sc and r['k'] == k]
        med = lambda key: S.median([r[key] for r in R if key in r and r[key] == r[key]] or [float('nan')])
        print(f'{sc:8s} k={k:3d}       ' + ' '.join(f'{med(m):13.1f}' for m in M) + f'   | {med("sym_fk"):.0f} {med("rpgo_pcmT_fk"):.0f} {med("rpgo_pcmL_fk"):.0f} | {med("sym_rd"):.0f} {med("rpgo_pcmT_rd"):.0f} {med("rpgo_pcmL_rd"):.0f}')
