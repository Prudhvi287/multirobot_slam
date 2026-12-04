"""Phase 4: re-test Phase 1/2 under the REAL Swarm-SLAM back-end configuration (read from cslam/src/back_end/decentralized_pgo.cpp).
Differences found between the real back-end and our earlier harness (see DOCS.md section 5d):
  (a) real initial values = every robot's own odometry poses, NOT aligned to a common frame ("raw" start, identity transforms);
  (b) real GNC call = gtsam GncOptimizer with DEFAULT params: no known inliers, so odometry/intra factors can also be down-weighted.
Here: starts raw / chain / stage1 (robust Stage 1), solver = GNC without known inliers (inter_only=False).
Usage: python3 phase4.py <kitti|graco> <trials> <rates comma list>   (rate 0 = clean)"""
import sys,glob,json,time,random; sys.path.insert(0,__import__('os').path.dirname(__import__('os').path.abspath(__file__)))
from harness import *; from stage1 import *
name=sys.argv[1]; TR=int(sys.argv[2]); RATES=[int(x) for x in sys.argv[3].split(',')]
from paths import K
from paths import G
ds=Dataset(name,K if name=='kitti' else G)
ref,_,_=solve_gnc(ds,chain_init(ds))          # same clean reference as phases 1-2
def dev(p,r): return float(np.sqrt(np.mean([np.sum((p[v].translation()-r[v].translation())**2) for v in p])))
def fake(rng):
    a,b,m=rng.choice(ds.inter); r=ds.own[b]; i=ds.idx[b]; n=len(ds.per[r])
    for _ in range(50):
        j=i+rng.choice([-1,1])*rng.randint(30,300)
        if 0<=j<n: return (a,ds.per[r][j],m)
    return (a,ds.per[r][(i+100)%n],m)
STARTS={'raw':lambda cl:dict(ds.init),'chain':lambda cl:start_chain(ds,cl),'stage1':lambda cl:start_stage1(ds,cl,robust=True)}
out=[]; rng=random.Random(11)
for k in RATES:
    for t in range(1 if k==0 else TR):
        fk=[fake(rng) for _ in range(k)]; cl=list(ds.inter)+fk; rng.shuffle(cl)
        sols={}
        for sn,sf in STARTS.items():
            E=ds.odom+ds.intra+cl; r=dict(rate=k,trial=t,start=sn)
            try:
                t0=time.perf_counter(); st=sf(cl); g,w,E2=solve_gnc(ds,st,edges=E,inter_only=False); r['sec']=time.perf_counter()-t0
                ii=[i for i,(a,b,m) in enumerate(E2) if ds.own[a]!=ds.own[b]]; jj=[i for i,(a,b,m) in enumerate(E2) if ds.own[a]==ds.own[b]]
                r.update(inter_kept=int(sum(w[i]>0.5 for i in ii)),n_inter=len(ii),local_dropped=int(sum(w[i]<=0.5 for i in jj)),
                         ate=ds.joint_ate(g)[0],cost_start=ds.cost(st,E),cost_end=ds.cost(g,E)); sols[sn]=g; pass
            except Exception as e: r.update(error=str(e)[:80],ok=False)
            out.append(r)
        if 'chain' in sols:
            for o in out[-3:]:
                if o['start'] in sols: o['dev_vs_chain']=dev(sols[o['start']],sols['chain'])
        print(name,'rate',k,'trial',t,'done',flush=True); json.dump(out,open(f'out_phase4_{name}.json','w'))
