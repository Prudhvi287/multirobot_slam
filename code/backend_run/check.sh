#!/usr/bin/env bash
HERE=$(cd "$(dirname "$0")" && pwd); cd "$HERE/results"
python3 - <<'PY'
import sys,time; sys.path.insert(0,'..')
import gtsam,numpy,networkx; print('gtsam',getattr(gtsam,'__version__','?'),'numpy',numpy.__version__,'networkx',networkx.__version__)
from harness import *; from paths import K,G
for n,s in (('kitti',K),('graco',G)):
    ds=Dataset(n,s); print(n,'robots',len(ds.per),'vertices',len(ds.init),'odom',len(ds.odom),'intra',len(ds.intra),'inter',len(ds.inter),'gps',len(ds.gps))
    t=time.time(); sol,_,E=solve_gnc(ds,chain_init(ds)); print('  GNC solve %.1fs, joint ATE %.2f m'%(time.time()-t,ds.joint_ate(sol)[0]))
print('EXPECTED: kitti 2 robots/3699 vertices/4 inter, ATE ~11.5 ; graco 3 robots/2672 vertices/39 inter, ATE ~19.0')
PY
