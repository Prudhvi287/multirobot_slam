"""Phase 1b stress test: inject aliased (wrong) inter-robot closures, shuffle the order, and check whether the
GNC full solve started from each start still reaches the clean reference solution.
Aliased closure = a real closure (a, b, z) re-pointed to another keyframe b' of the same robot 30-300 keyframes
away, keeping z. It looks plausible to the front-end but is wrong by the keyframe offset.
Success = RMS position difference to the clean reference solution <= DEV_OK metres (frame anchored on robot 0)."""
import sys,glob,json,time,random; sys.path.insert(0,__import__('os').path.dirname(__import__('os').path.abspath(__file__)))
from harness import *; from stage1 import *
name=sys.argv[1]; TRIALS=int(sys.argv[2]); RATES=[int(x) for x in sys.argv[3].split(',')]; DEV_OK=3.0
from paths import K
from paths import G
ds=Dataset(name,K if name=='kitti' else G)
ref,_,_=solve_gnc(ds,chain_init(ds))        # clean reference
def dev(p): return float(np.sqrt(np.mean([np.sum((p[v].translation()-ref[v].translation())**2) for v in p])))
def fake(rng):
    a,b,m=rng.choice(ds.inter); r=ds.own[b]; i=ds.idx[b]; n=len(ds.per[r])
    for _ in range(50):
        j=i+rng.choice([-1,1])*rng.randint(30,300)
        if 0<=j<n: return (a,ds.per[r][j],m)
    return (a,ds.per[r][(i+100)%n],m)
STARTS={'A_chain':lambda c:start_chain(ds,c),'B_last':lambda c:start_last(ds,c),
        'C1_stage1_LM':lambda c:start_stage1(ds,c),'C2_stage1_GNC':lambda c:start_stage1(ds,c,robust=True)}
res=[]; rng=random.Random(7)
for k in RATES:
    for t in range(TRIALS):
        fk=[fake(rng) for _ in range(k)]; cl=list(ds.inter)+fk; rng.shuffle(cl)
        E=ds.odom+ds.intra+cl
        for sn,fn in STARTS.items():
            st=fn(cl); t0=time.time(); sol,w,_=solve_gnc(ds,st,edges=E); sec=time.time()-t0
            ii=[i for i,(a,b,m) in enumerate(E) if ds.own[a]!=ds.own[b]]
            fake_set=set(id(x) for x in fk); acc_fake=sum(1 for i in ii if w[i]>0.5 and any(E[i] is x for x in fk))
            res.append(dict(rate=k,trial=t,start=sn,start_dev=dev(st),dev=dev(sol),ok=dev(sol)<=DEV_OK,sec=sec,fake_accepted=acc_fake,kept=int(sum(w[i]>0.5 for i in ii))))
        print(name,'rate',k,'trial',t,'done',flush=True)
        json.dump(res,open(f'out_phase1b_{name}.json','w'))
