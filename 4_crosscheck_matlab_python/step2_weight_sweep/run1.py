import sys,json,os,time
sys.path.insert(0,'/home/claude/hess/python_ref')
import hess_ref as h, numpy as np
exp,c,m,k,extra=sys.argv[1],sys.argv[2],sys.argv[3],float(sys.argv[4]),sys.argv[5]
out=f'/home/claude/hess/step2/runs/{exp}_{c}_{m}_k{k:g}_{extra}.json'
if os.path.exists(out): sys.exit(0)
p=dict(h.P); p['wI0']*=k; p['wdI0']*=k
seed=None
if extra.startswith('seed'): seed=int(extra[4:])
elif extra.startswith('Cdc'): p['Cdc']=float(extra[3:])
elif extra.startswith('Csc'): p['Csc']=float(extra[3:])
t0=time.time()
K,L=h.simulate(f'/home/claude/hess/cycles/{c}.csv',m,p=p,noise_seed=seed)
dt=0.1; Rb=p['Rb']; eb=p['eta_b']; es=p['eta_sc']
conv=lambda P,e: np.where(P>=0,P*(1/e-1),-P*(1-e))
r=dict(exp=exp,cycle=c,method=m,k=k,extra=extra,seed=seed,Cdc=p['Cdc'],Csc=p['Csc'])
r.update({kk:(float(v) if np.ndim(v)==0 else None) for kk,v in K.items()})
r['loss_b_Wh']=float(np.sum(Rb*L['Ib']**2)*dt/3600)
r['loss_cb_Wh']=float(np.sum(conv(L['Pb'],eb))*dt/3.6)
r['loss_cs_Wh']=float(np.sum(conv(L['Psc'],es))*dt/3.6)
r['loss_tot_Wh']=r['loss_b_Wh']+r['loss_cb_Wh']+r['loss_cs_Wh']
r['thr_sc_Wh']=float(np.sum(np.abs(L['Psc']))*dt/3.6)
r['thr_b_Ah']=float(np.sum(np.abs(L['Ib']))*dt/3600)
r['Vdc_min']=float(np.min(L['Vdc'])); r['Vdc_max']=float(np.max(L['Vdc']))
r['finite']=bool(np.all(np.isfinite(L['Ib'])) and np.all(np.isfinite(L['Vdc'])))
r['runtime_s']=time.time()-t0
json.dump(r,open(out,'w'),indent=1)
print(out,round(r['runtime_s'],1))
