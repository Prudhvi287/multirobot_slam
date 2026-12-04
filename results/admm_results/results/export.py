import sys,glob,json,csv; sys.path.insert(0, __import__('os').path.dirname(__import__('os').path.abspath(__file__)))
from admm import *
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
name,snap,rho,n=sys.argv[1],glob.glob(sys.argv[2])[0],float(sys.argv[3]),int(sys.argv[4])
V,E,per,own,gps,Vi=load(snap); init=frame_init(Vi,E,per,own); first=per[0][0]
cen=central(E,init,first); x,h=admm(E,per,own,init,first,rho,n,local_iters=5,ref=cen,damp=0.0)
with open(f'results/{name}_poses.csv','w') as f:
    w=csv.writer(f); w.writerow(['robot','vertex_id','init_x','init_y','init_z','central_x','central_y','central_z','admm_x','admm_y','admm_z'])
    for r in per:
        for v in per[r]: w.writerow([r,v,*init[v].translation(),*cen[v].translation(),*x[v].translation()])
with open(f'results/{name}_convergence.csv','w') as f:
    w=csv.writer(f); w.writerow(['iter','cost','max_consensus_residual','rmse_pos_vs_central_m','cumulative_bytes'])
    for q in h: w.writerow([q['it'],q['cost'],q['resid'],q['dpose'],q['bytes']])
cc=cost(E,cen); json.dump(dict(name=name,rho=rho,iters=n,cost_init=cost(E,init),cost_central=cc,cost_admm=h[-1]['cost'],rmse_vs_central=h[-1]['dpose'],bytes=h[-1]['bytes']),open(f'results/{name}_summary.json','w'),indent=1)
fig,ax=plt.subplots(1,3,figsize=(15,4.2))
it=[q['it'] for q in h]
ax[0].semilogy(it,[q['cost'] for q in h],label='consensus (distributed)'); ax[0].axhline(cc,c='k',ls='--',label='centralized'); ax[0].set_xlabel('iteration'); ax[0].set_ylabel('total pose-graph cost'); ax[0].legend(); ax[0].set_title(f'{name}: cost')
ax[1].semilogy(it,[q['dpose'] for q in h]); ax[1].set_xlabel('iteration'); ax[1].set_ylabel('RMS position diff vs centralized (m)'); ax[1].set_title('distance to centralized solution')
cols=['tab:blue','tab:orange','tab:green']
for r in per:
    for P_,ls,l in ((init,':','init'),(cen,'-','central'),(x,'--','distributed')):
        t=np.array([P_[v].translation() for v in per[r]]); ax[2].plot(t[:,0],t[:,1],ls,c=cols[r],lw=1,label=f'r{r} {l}' if r==0 or True else None)
ax[2].set_aspect('equal'); ax[2].set_title('trajectories (x-y, m)'); ax[2].legend(fontsize=6,ncol=2)
plt.tight_layout(); plt.savefig(f'results/{name}_admm.png',dpi=150)
print(name,'done',h[-1]['cost'],cc)
