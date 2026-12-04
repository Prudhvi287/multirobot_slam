"""Phase 4c (REAL Swarm-SLAM GNC config: no known inliers). Derived from phase2b.py.
Phase 2b (GNC downstream with GPS ATE). Derived from phase2.py: only GNC solves, records joint ATE vs GPS.
Phase 2 stress test: closure filters on the SAME injected-closure trials as phase1b (same seed and call order).
Per trial and filter: precision/recall of kept closures (real = true, injected = false), then a downstream solve on
the kept closures from the chain start of the kept set:
   LM  (cheap; shows whether the filter alone is enough)   success = within 3 m RMS of the clean LM reference
   GNC (Swarm-SLAM's solver; only for two filter settings) success = within 3 m RMS of the clean GNC reference (as in 1b)
'none' = no filter, LM on all closures (control)."""
import sys,glob,json,time,random; sys.path.insert(0,__import__('os').path.dirname(__import__('os').path.abspath(__file__)))
from harness import *; from stage1 import *; from filters import *
name=sys.argv[1]; TRIALS=int(sys.argv[2]); RATES=[int(x) for x in sys.argv[3].split(',')]; DEV_OK=3.0
from paths import K
from paths import G
ds=Dataset(name,K if name=='kitti' else G)
ref_gnc,_,_=solve_gnc(ds,chain_init(ds),inter_only=False); ref_lm,_=solve_lm(ds,chain_init(ds))
def dev(p,ref): return float(np.sqrt(np.mean([np.sum((p[v].translation()-ref[v].translation())**2) for v in p])))
def fake(rng):                                  # identical to phase1b
    a,b,m=rng.choice(ds.inter); r=ds.own[b]; i=ds.idx[b]; n=len(ds.per[r])
    for _ in range(50):
        j=i+rng.choice([-1,1])*rng.randint(30,300)
        if 0<=j<n: return (a,ds.per[r][j],m)
    return (a,ds.per[r][(i+100)%n],m)
FILT={'none':lambda c:np.ones(len(c),bool),
      'PCM_eps5':lambda c:pcm_filter(ds,c,5),'PCM_eps20':lambda c:pcm_filter(ds,c,20),'PCM_eps100':lambda c:pcm_filter(ds,c,100),
      'S1GNC_s10':lambda c:s1_gnc_filter(ds,c,10),'S1GNC_s50':lambda c:s1_gnc_filter(ds,c,50)}
GNC_ON={'none','PCM_eps20','PCM_eps100','S1GNC_s50'}
res=[]; rng=random.Random(7)
for k in RATES:
    for t in range(TRIALS):
        fk=[fake(rng) for _ in range(k)]; cl=list(ds.inter)+fk; rng.shuffle(cl)
        isreal=np.array([not any(c is x for x in fk) for c in cl])
        for fn,f in FILT.items():
            t0=time.time(); m=f(cl); fsec=time.time()-t0; kept=[c for c,mm in zip(cl,m) if mm]
            tp=int((m&isreal).sum()); r=dict(rate=k,trial=t,filter=fn,kept=int(m.sum()),real_kept=tp,fake_kept=int(m.sum())-tp,
                       n_real=int(isreal.sum()),filter_sec=fsec)
            if fn not in GNC_ON: continue
            st=start_chain(ds,kept)
            if len(kept)>0:
                t1=time.time(); g,w,E2=solve_gnc(ds,st,edges=ds.odom+ds.intra+kept,inter_only=False); sec=time.time()-t1
                ii=[i for i,(a,b,mm) in enumerate(E2) if ds.own[a]!=ds.own[b]]; gk=int(sum(w[i]>0.5 for i in ii))
            else: g,sec,gk=st,0.0,0
            r.update(gnc_dev=dev(g,ref_gnc),gnc_ok=dev(g,ref_gnc)<=DEV_OK,gnc_ate=ds.joint_ate(g)[0],gnc_kept_after=gk,gnc_sec=sec)
            res.append(r)
        print(name,'rate',k,'trial',t,'done',flush=True)
        json.dump(res,open(f'out_phase4c_{name}.json','w'))
