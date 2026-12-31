"""Audit both reward branches, masks, resets, raw observation inference and official-start dynamics."""
from vec import *
from pathlib import Path
from ppo_eval_infer import Policy
import subprocess,json,tempfile
cases=json.loads(Path("public.json").read_text())["scenarios"]
assert len(cases)==48
v=Vec(48,threads=2)
sparse=Vec(48,dense=False,threads=2)
assert np.all(v.obs[:,12:16]==-1)
# Deterministic test actor. No trained weights are needed for parity checks.
with tempfile.TemporaryDirectory() as tmp:
 fixture=Path(tmp)/"test.npz"
 rng=np.random.default_rng(31)
 np.savez(fixture,activation="tanh",obs_norm=0,eps=0.,obs_mean=np.zeros(20,"f"),obs_var=np.ones(20,"f"),
          W0=rng.normal(0,.01,(16,20)).astype("f"),b0=np.zeros(16,"f"),
          W1=rng.normal(0,.02,(16,16)).astype("f"),b1=np.zeros(16,"f"),W2=rng.normal(0,.02,(4,16)).astype("f"),b2=np.zeros(4,"f"))
 actor=Policy(fixture)
with tempfile.TemporaryDirectory() as d:
 binary=Path(d)/'p.bin';trace=Path(d)/'run.trace'
 actor.binary(binary)
 rows=json.loads(subprocess.check_output(['./ppo_runner','--suite','public.json','--policy',binary,'--trace',trace]))
 trace=np.loadtxt(trace,dtype=np.float32)
lens=np.array([r["steps"] for r in rows])
assert lens.sum()==len(trace)
off=lens.cumsum()-lens
ds=do=dr=0.
dp=float(np.max(np.abs(np.array([actor(r[18:38].tolist()) for r in trace[off]])-trace[off,38:])))
assert dp<1e-4
reasons=['','gate','ground','bounds','finish','timeout','invalid_action']
state=np.empty((48,17),np.float32)
for t in range(lens.max()):
 ids=np.where(lens>t)[0]
 ref=trace[off[ids]+t]
 a=np.zeros((48,4),np.float32);a[ids]=ref[:,38:]
 do=max(do,float(np.max(abs(v.obs[ids]-ref[:,18:38]))))
 previous=v.passed.copy()
 pos=np.array([c['position'] for c in cases],np.float32) if not t else state[:,:3].copy()
 v.step(a,False,state);sparse.step(a,False)
 ds=max(ds,float(np.max(abs(state[ids]-ref[:,:17]))))
 assert np.array_equal(v.passed,sparse.passed) and np.array_equal(v.reason,sparse.reason)
 assert np.array_equal(v.reason[ids]>0,lens[ids]==t+1)
 assert np.array_equal(v.passed[ids]%np.array([len(cases[i]['gates']) for i in ids]),ref[:,17])
 goal=np.array([cases[i]['gates'][previous[i]%len(cases[i]['gates'])][:3] for i in ids],np.float32)
 dist=np.linalg.norm(state[ids,:3].astype(float)-goal,axis=1)
 old=np.linalg.norm(pos[ids].astype(float)-goal,axis=1)
 plain=np.minimum(.99,old-dist)-.001*np.linalg.norm(state[ids,10:13].astype(float),axis=1)
 fail=np.isin(v.reason[ids],[1,2,3]);passed=previous[ids]<v.passed[ids]
 target=np.where(fail,-10,np.where(passed,1-dist/.325,plain))
 valid=v.reason[ids]!=5
 if valid.any():dr=max(dr,float(np.max(np.abs(target[valid]-v.r[ids][valid]))))
 assert np.array_equal(sparse.r[ids],np.where(fail,-10,passed+10*(v.reason[ids]==4)))
assert ds==0 and do==0 and dr<1e-5
assert all(reasons[v.reason[i]]==r["reason"] and r["gates"]==v.passed[i] for i,r in enumerate(rows))
# Work backwards from the observation and next-gate feature to independently check resets.
n=256
for i,c in enumerate(cases):
 e=Vec(n,single=i)
 lib.train_reset(e.obj,ptr(e.obs),i,1.,20261231+i)
 gates=np.array(c["gates"],np.float32).astype(float)
 xyz=gates[:,:3];yaw=gates[:,3];cos=np.cos(yaw);sin=np.sin(yaw)
 dx,dy,dz=(np.roll(xyz,-1,axis=0)-xyz).T
 f=np.column_stack((cos*dx+sin*dy,cos*dy-sin*dx,dz))
 err=np.linalg.norm(e.obs[:,None,16:19]-f[None,:,:],axis=2)
 ids=err.argmin(axis=1)
 assert err.min(axis=1).max()<3e-5,(i,err.min(axis=1).max())
 def unrotate(a):
  x,y,z=a.T
  return np.column_stack((cos[ids]*x-sin[ids]*y,sin[ids]*x+cos[ids]*y,z))
 pos=unrotate(e.obs[:,:3])+xyz[ids]
 assert (np.abs(unrotate(e.obs[:,3:6]))<.50001).all()
 assert (np.abs(e.obs[:,6:8])<np.pi/9+1e-5).all()
 assert (np.abs(e.obs[:,9:12])<=.10001).all() and (np.abs(e.obs[:,12:16])<=1).all()
 assert (pos[:,:2]>=xyz[:,:2].min(axis=0)-18.0001).all() and (pos[:,:2]<=xyz[:,:2].max(axis=0)+18.0001).all()
 assert pos[:,2].min()>=-5.00001 and pos[:,2].max()<=.00001
 delta=pos[:,None,:2]-xyz[None,:,:2]
 behind=(delta[:,:,0]*cos+delta[:,:,1]*sin)<0
 dist=np.linalg.norm(delta,axis=2)
 dist[(behind.any(axis=1)[:,None])&~behind]=np.inf
 assert np.array_equal(dist.argmin(axis=1),ids)
rng=np.random.default_rng(3)
n=100;t=2000
r=rng.normal(size=(t,n)).astype(np.float32)
done=(rng.random((t,n))<.05).astype(np.int32)
value=rng.normal(size=(t+1,n)).astype(np.float32)
adv=np.empty_like(r)
lib.gae(t,n,.999,.95,ptr(r),ptr(done),ptr(value),ptr(adv))
calc=np.zeros((t+1,n),np.float64)
for i in reversed(range(t)):
 calc[i]=r[i].astype(float)-value[i]+.999*(1-done[i])*(value[i+1]+.95*calc[i+1])
gae=float(np.max(np.abs(adv-calc[:-1])))
assert gae<2e-5
result=dict(official_races=len(rows),transitions=len(trace),state_error=ds,observation_error=do,dense_reward_max_error=dr,
            sparse_reward_mismatches=0,finishes=int((v.reason==4).sum()),crossings=int(v.passed.sum()),python_first_action_max_error=dp,
            uniform_reset_samples=len(cases)*256,gae_max_error=gae)
print(result)
Path('parity.json').write_text(json.dumps(result,indent=2))
