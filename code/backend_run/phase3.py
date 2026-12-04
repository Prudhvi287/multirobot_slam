"""Phase 3: two-tier update schedule, replayed in closure-arrival order (GRACO, 39 real closures; KITTI has only 4, too few).
Closures arrive one by one (order = progress of the later endpoint through its robot's trajectory).
  Tier 1 (cheap)  : robust Stage 1 (one SE(3) per robot, GNC) on the closures that have arrived -> placement of every robot.
  Tier 2 (full)   : GNC-TLS pose-graph solve on all arrived closures (what Swarm-SLAM runs each time).
Policies:
  full_every1   Tier 2 at every arrival (baseline)
  twotier_N     Tier 1 at every arrival, Tier 2 every N arrivals and at the last arrival   (N = 5, 10)
  tier1_only    Tier 1 only (never full)
  full_end      Tier 2 once, at the last arrival
Per policy: total compute (s), final joint ATE vs GPS and RMS deviation from full_every1's final solution, and the
'current estimate' error after each arrival (joint ATE of the latest tier-1 placement, or of the latest full solution
if that is newer) -> mean and max over arrivals.  Scenarios: clean, and k injected wrong closures (seeded).
P3_REAL=1 -> Tier 2 uses Swarm-SLAM's real GNC config (no known inliers), output out_phase3_real.json.
Usage: python3 phase3.py <n_fake_scenarios> <k_fakes>"""
import os,sys,glob,json,time,random; sys.path.insert(0,__import__('os').path.dirname(__import__('os').path.abspath(__file__)))
from harness import *; from stage1 import *
from paths import G
ds=Dataset('graco',G); NS=int(sys.argv[1]); KF=int(sys.argv[2])
def dev(p,ref): return float(np.sqrt(np.mean([np.sum((p[v].translation()-ref[v].translation())**2) for v in p])))
def prog(c): return max(ds.idx[c[0]]/len(ds.per[ds.own[c[0]]]), ds.idx[c[1]]/len(ds.per[ds.own[c[1]]]))
def fake(rng):
    a,b,m=rng.choice(ds.inter); r=ds.own[b]; i=ds.idx[b]; n=len(ds.per[r])
    for _ in range(50):
        j=i+rng.choice([-1,1])*rng.randint(30,300)
        if 0<=j<n: return (a,ds.per[r][j],m)
    return (a,ds.per[r][(i+100)%n],m)
def tier1(cl): return start_stage1(ds,cl,robust=True)
def tier2(cl):
    st=start_chain(ds,cl); g,_,_=solve_gnc(ds,st,edges=ds.odom+ds.intra+cl,inter_only=(os.environ.get('P3_REAL')!='1')); return g
def run(seq,policy,N=None):
    t_tot=0.0; err=[]; cur=None; nfull=0; last_full=None
    for i in range(len(seq)):
        cl=seq[:i+1]; t0=time.perf_counter(); est=None
        full = policy=='full_every1' or (policy.startswith('twotier') and ((i+1)%N==0 or i==len(seq)-1)) or (policy=='full_end' and i==len(seq)-1)
        if policy in ('twotier_5','twotier_10','tier1_only') :
            est=tier1(cl)
        if full: est=tier2(cl); nfull+=1; last_full=est
        t_tot+=time.perf_counter()-t0
        if est is None: est=cur            # full_end: no new estimate (keeps the previous one)
        cur=est
        err.append(None if cur is None else ds.joint_ate(cur)[0])
    return dict(policy=policy,total_sec=t_tot,n_full=nfull,final=cur,err=err)
POL=[('full_every1',None),('twotier_5',5),('twotier_10',10),('tier1_only',None),('full_end',None)]
out=[]
for sc in range(NS+1):
    rng=random.Random(100+sc)
    cl=list(ds.inter); fk=[]
    if sc>0: fk=[fake(rng) for _ in range(KF)]; cl+=fk
    cl.sort(key=prog); isfake=[any(c is x for x in fk) for c in cl]
    res={}
    for p,N in POL: res[p]=run(cl,p,N); print('scenario',sc,p,round(res[p]['total_sec'],1),'s',flush=True)
    ref=res['full_every1']['final']
    for p,_ in POL:
        r=res[p]; e=[x for x in r['err'] if x is not None]
        out.append(dict(scenario=sc,k_fake=len(fk),policy=p,total_sec=r['total_sec'],n_full=r['n_full'],final_ate=ds.joint_ate(r['final'])[0],
                        dev_vs_full=dev(r['final'],ref),mean_err=float(np.mean(e)),max_err=float(np.max(e)),err_series=r['err']))
    json.dump(out,open('out_phase3_real.json' if os.environ.get('P3_REAL')=='1' else 'out_phase3.json','w'))
