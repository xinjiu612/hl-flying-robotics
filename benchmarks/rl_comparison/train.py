import os,sys,time,math,json
from pathlib import Path
import numpy as np
import torch
from torch import nn
from vec import *
torch.set_num_threads(1)
torch.set_num_interop_threads(1)
torch.backends.cuda.matmul.allow_tf32=False
assert Path("parity.json").is_file() and torch.cuda.is_available()
D='cuda'
from ppo_eval_infer import Policy
import subprocess,hashlib
runs=dict(sparse=('64x3',[64]*3),dense=('64x3',[64]*3))
marks=[50000,150000,500000,1000000,2000000,5000000,10000000,20000000,35000000,50000000,75000000,100000000]
def net(dims,out,gain):
 layers=[]
 for i,j in zip([20]+dims,dims+[out]):
  m=nn.Linear(i,j)
  nn.init.orthogonal_(m.weight,gain if j==out else math.sqrt(2))
  nn.init.zeros_(m.bias)
  layers.append(m)
  if j!=out:layers.append(nn.Tanh())
 return nn.Sequential(*layers).to(D)
def savejson(path,obj):
 p=Path(path)
 p.with_suffix(".tmp").write_text(json.dumps(obj,indent=2,allow_nan=False))
 p.with_suffix(".tmp").replace(p)
def array(t):return t.detach().cpu().numpy()
class Trainer:
 def __init__(self,tag,limit,single,seed):
  self.t0=time.monotonic()
  self.tag=tag
  self.single=single
  self.limit=limit
  self.n=n=100;self.h=2000;self.mb=5000
  self.epochs=10;self.lr0=3e-4
  self.gamma=.999;self.lam=.95;self.ent=0.
  self.e=Vec(n,single,tag!='sparse',int(os.getenv('NT',4)))
  uniform=float(os.getenv('UNIFORM', '.8'))
  lib.train_reset(self.e.obj,ptr(self.e.obs),single,uniform,seed)
  name,dims=runs[tag]
  torch.manual_seed(seed)
  self.rng=np.random.default_rng(seed)
  self.actor=net(dims,4,.01);self.critic=net([256]*3,1,1.)
  self.logstd=nn.Parameter(torch.full((4,),0.,device=D))
  self.lr=torch.tensor(self.lr0,device=D)
  self.params=list(self.actor.parameters())+[self.logstd]
  self.vparams=list(self.critic.parameters())
  self.opt=torch.optim.Adam(self.params+self.vparams,lr=self.lr,eps=1e-5,fused=True,capturable=True)
  self.mean=torch.zeros(20,device=D);self.var=torch.ones(20,device=D)
  self.steps=self.eps=0
  self.count=0.
  self.curve=[]
  self.path=Path('checkpoints')/(tag+'_'+name if single<0 else tag)
  self.marks=set(marks if single<0 else range(1000000,limit+1,1000000))
  self.marks.add(limit)
  self.suite=Path('public.json')
  if single>=0:
   self.suite=Path('dev_'+str(single)+'.json')
   savejson(self.suite,dict(scenarios=[json.loads(Path('public.json').read_text())['scenarios'][single]]))
  self.path.mkdir(parents=True,exist_ok=True)
  self.config=dict(run=tag+'_'+name,seed=seed,single=single,n=n,horizon=self.h,batch_size=self.mb,epochs=self.epochs,lr=self.lr0,actor_dims=dims,actor_params=sum(p.numel() for p in self.actor.parameters()),critic_dims=[256]*3,activation="tanh",gamma=self.gamma,gae_lambda=self.lam,clip=.2,ent=self.ent,logstd_init=0.,obs_norm=False,uniform=uniform,limit=limit,max_grad_norm=.5,vf_coef=.5)
  print(self.config,flush=True)
  self.graph=None
  self.make_rollout()
 def norm(self,x):return x
 @torch.no_grad()
 def make_rollout(self):
  self.src=torch.zeros((self.n,20),device=D)
  for i in range(5):self.actor(self.norm(self.src))
  self.act_graph=torch.cuda.CUDAGraph()
  with torch.cuda.graph(self.act_graph):
   self.action=self.actor(self.norm(self.src))
  self.xhost=torch.empty_like(self.src,device='cpu',pin_memory=True)
  self.ahost=torch.empty_like(self.action,device='cpu',pin_memory=True)
  self.x_np=self.xhost.numpy();self.a_np=self.ahost.numpy()
 def act(self,obs):
  self.x_np[:len(obs)]=obs
  self.src.copy_(self.xhost,non_blocking=True)
  self.act_graph.replay()
  self.ahost.copy_(self.action)
  return self.a_np[:len(obs)]
 @torch.no_grad()
 def collect(self,num):
  n=self.n;e=self.e;t=(num+n-1)//n
  obs=np.empty((t+1,n,20),np.float32);a=np.empty((t,n,4),np.float32)
  noise=self.rng.standard_normal(a.shape,dtype=np.float32)
  std=array(self.logstd.exp());noise*=std
  done=np.zeros((t,n),np.int32);r=np.zeros((t,n),np.float32)
  maxpass=0;train_pass=0
  running_eps=0
  for k in range(t):
   obs[k]=e.obs
   np.add(self.act(e.obs),noise[k],out=a[k])
   used=min(n,num-k*n)
   e.step(np.clip(a[k],-1,1),active=used)
   r[k,:used]=e.r[:used];done[k,:used]=e.reason[:used]
   running_eps+=int(np.count_nonzero(done[k]))
   at=self.steps+(k+1)*n
   if at in self.marks and k+1<t:self.checkpoint(at,self.eps+running_eps)
   maxpass=max(maxpass,int(e.passed.max()))
   train_pass+=int(e.passed[:used][e.reason[:used]>0].sum())
  obs[t]=e.obs
  raw=torch.as_tensor(obs.reshape(-1,20),device=D)
  x=self.norm(raw);v=array(self.critic(x).flatten())
  adv=np.empty_like(r)
  if num<t*n:
   # Zero advantage on unstepped padding, preserving the previous bootstrap.
   r.reshape(-1)[num:]=v[num:t*n]-self.gamma*v[num+n:(t+1)*n]
  lib.gae(t,n,self.gamma,self.lam,ptr(r),ptr(done),ptr(v),ptr(adv))
  self.eps+=int(np.count_nonzero(done))
  self.steps+=num
  av=torch.as_tensor(adv.flatten()[:num],device=D)
  ret=av+torch.as_tensor(v[:num],device=D)

  act=torch.as_tensor(a.reshape(-1,4)[:num],device=D)
  oldlog=self.logp(act,self.actor(x[:num]))
  data=torch.cat([x[:num],act,oldlog[:,None],av[:,None],ret[:,None]],dim=1)
  return data,raw[:num],(maxpass,train_pass,int(np.count_nonzero(done)),float(r.sum()/num))
 def logp(self,act,mu):
  return (-.5*((act-mu)*(-self.logstd).exp()).square()-self.logstd).sum(1)
 def update(self):
  self.opt.zero_grad(set_to_none=True)
  x=self.mbdata[:,:20];a=self.mbdata[:,20:24];oldlog,adv,ret=self.mbdata[:,24:].unbind(1)
  adv=(adv-adv.mean())/(adv.std()+1e-8)
  lr=self.logp(a,self.actor(x))-oldlog
  ratio=lr.exp()
  ploss=-torch.minimum(ratio*adv,ratio.clamp(.8,1.2)*adv).mean()-self.ent*self.logstd.sum()
  value=self.critic(x).flatten()
  vloss=.5*(value-ret).square().mean()
  (ploss+vloss).backward()
  nn.utils.clip_grad_norm_(self.params+self.vparams,.5)
  self.opt.step()
  return torch.stack([(ratio.detach()-1-lr.detach()).mean(),vloss.detach()])
 def learn(self,data,raw):
  size=len(data)
  batches=math.ceil(size/self.mb)
  scores=[]
  for epoch in range(self.epochs):
   ix=torch.randperm(size,device=D)
   if len(ix)<batches*self.mb:ix=torch.cat((ix,torch.randint(size,(batches*self.mb-size,),device=D)))
   for row in ix.view(-1,self.mb).unbind():
    if self.graph is None:
     self.mbdata=data[row]
     for _ in range(1):scores.append(self.update())
     self.graph=torch.cuda.CUDAGraph()
     with torch.cuda.graph(self.graph):self.metrics=self.update()
    else:
     torch.index_select(data,0,row,out=self.mbdata)
     self.graph.replay()
     scores.append(self.metrics.clone())
  return array(torch.stack(scores).mean(0))
 def checkpoint(self,at,eps):
  name=f'{at:09d}.npz'
  path=self.path/name
  arrays=dict(obs_mean=array(self.mean),obs_var=array(self.var),obs_count=0.,obs_norm=0,eps=0.,clip=0.,activation='tanh',log_std=array(self.logstd),cumulative_steps=at,cumulative_episodes=eps)
  for i,m in enumerate(self.actor[::2]):arrays.update({f'W{i}':array(m.weight),f'b{i}':array(m.bias)})
  np.savez(path,**arrays)
  binary=path.with_suffix('.bin')
  Policy(path).binary(binary)
  races=json.loads(subprocess.check_output(['./ppo_runner','--suite',self.suite,'--policy',binary]))
  binary.unlink()
  results=[{k:r[k] for k in ('seed','reason','steps','gates','crossings','total_s')} for r in races]
  assert all(r['reason'] not in ('policy_failure','invalid_action') for r in results)
  f=[r['reason']=='finish' for r in results]
  gates=sum(r['gates'] for r in results)
  counts=np.empty(2,np.int32);lib.reset_counts(self.e.obj,ptr(counts))
  assert counts[0]==eps+self.n
  elapsed=time.monotonic()-self.t0
  row=dict(checkpoint=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest(),cumulative_steps=at,cumulative_episodes=eps,updated_through=self.steps,uniform_resets=int(counts[1]),official_resets=int(counts[0]-counts[1]),wall_time_s=elapsed,sps=at/elapsed,dev_finishes=sum(f[:24]),dev_rot_finishes=sum(f[24:]),total_finishes=sum(f),total_gates=gates,mean_gates_passed=gates/len(races),mean_time_s=sum(r['steps'] for r in results if r['reason']=='finish')*.01/sum(f) if any(f) else None,races=results)
  self.curve.append(row)
  savejson(self.path/'curve.json',dict(config=self.config,milestones=self.curve))
  print('EVAL',self.tag,at,eps,'finishes',sum(f),'gates',gates,'time',row['mean_time_s'],'sps',round(at/elapsed),'std',array(self.logstd.exp()),'first',results[0]['reason'],results[0]['steps'],flush=True)
 def train(self):
  assert self.limit%(self.n*self.h)==0
  while self.steps<self.limit:
   data,raw,info=self.collect(self.n*self.h)
   stats=self.learn(data,raw)
   if not np.isfinite(stats).all():raise RuntimeError('nonfinite loss')
   if self.steps%1000000==0:print('TRAIN',self.tag,self.steps,'kl,v',stats,'maxpass,pass,eps,r',info,flush=True)
   if self.steps in self.marks:self.checkpoint(self.steps,self.eps)
if __name__=='__main__':
 if len(sys.argv) not in (3,4) or sys.argv[1] not in runs or int(sys.argv[2]) % 200000 or int(sys.argv[2]) <= 0:
  sys.exit('Usage: python3 train.py sparse|dense STEPS [course_index] (positive multiple of 200000)')
 tag=sys.argv[1]
 with torch.cuda.stream(torch.cuda.Stream()):
  Trainer(tag,int(sys.argv[2]),int(sys.argv[3]) if len(sys.argv)>3 else -1,int(os.getenv('SEED',20261231))).train()
