import sys,json,re,subprocess as sp,numpy as np
from pathlib import Path
H=Path(__file__).resolve().parent
def load(p):return np.loadtxt(str(p),ndmin=2)
def rms(v):return float(np.sqrt(np.mean(np.sum(v*v,axis=1))))
def score(d):
 r=json.loads((d/'status.json').read_text())
 root=H/'maps'/r['name']
 m=json.loads((root/'map.json').read_text())
 if not (d/'epoch').exists():return r
 a=float((d/'epoch').read_text())
 dur=min(r['deadline'],r['stop']-a)
 data=load(d/'odom')
 data=data[np.unique(data[:,0],return_index=True)[1]]
 data[:,0]-=a
 dur=min(dur,data[-1,0])
 if dur<.04 or not (d/'scans').stat().st_size:return r
 def interp(t):
  return np.stack([np.interp(t,data[:,0],v) for v in data[:,1:].T],1)
 t=np.arange(0,dur+.0000001,.02)
 sample=interp(t)
 position=np.vstack((interp([0])[:,:3],data[(data[:,0]>0)&(data[:,0]<dur),1:4],interp([dur])[:,:3]))
 position.astype('<f8').tofile(d/'path')
 dist,collisions=sp.check_output([str(H/'build/clearance'),str(d/'path'),str(root/'xyz')],text=True).split()
 v=sample[:,3:6]
 jerk=np.diff(v,n=2,axis=0)*2500
 q=sample[:,6:10]
 q=q/np.linalg.norm(q,axis=1)[:,None]
 x,y,z,w=q.T
 angles=np.stack([np.arctan2(2*(w*x+y*z),1-2*(x*x+y*y)),np.arcsin(np.clip(2*(w*y-x*z),-1,1)),np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z))],1)
 rates=np.diff(np.unwrap(angles,axis=0),axis=0)*50
 s=load(d/'scans')
 s[:,0]-=a;s[:,4]-=a
 s=s[(s[:,0]>=0)&(s[:,0]<=dur)]
 if len(s)==0:return r
 cov=100*s[:,1]/m['reachable']
 r.update(duration_s=dur,minimum_clearance_m=float(dist),collision_episodes=int(collisions),path_m=float(np.linalg.norm(np.diff(position,axis=0),axis=1).sum()),jerk_rms=rms(jerk),rp_rate_rms=rms(rates[:,:2]),yaw_rate_rms=rms(rates[:,2:]),peak_speed_m_s=float(np.linalg.norm(v,axis=1).max()),start_xyz=position[0].tolist(),end_xyz=position[-1].tolist(),z_range=[float(position[:,2].min()),float(position[:,2].max())],raw_odom_count=len(position),raw_odom_max_gap_s=float(np.diff(data[:,0]).max()),scans=len(s),scan_hz=len(s)/dur,max_abs_scan_odom_dt_s=float(s[:,3].max()),scan_delay_p95_s=float(np.percentile(s[:,4]-s[:,0],95)),median_returns=float(np.median(s[:,2])),covered_voxels=int(s[-1,1]),denominator=m['reachable'],coverage_pct=float(cov[-1]))
 for k in [60,120,180]:
  idx=np.flatnonzero(s[:,0]<=k)
  r['coverage_'+str(k)]=float(cov[idx[-1]]) if len(idx) and dur>=k-.001 else None
 for k in [80,90,95]:
  idx=np.flatnonzero(cov>=k)
  r['T'+str(k)]=float(s[idx[0],0]) if len(idx) else None
 log=re.sub(r'\x1b\[[0-9;]*m','',(d/'launch.log').read_text(errors='replace'))
 if r['method']=='base':
  if m['evaluation_resolution']==.1:
   lat=1000*np.array([float(x) for x in re.findall(r'Total time:\s*([0-9.]+)',log)])
  else:
   lat=np.array([float(x) for x in re.findall(r'call planner\s*:\s*([0-9.]+)',log)])
  r['trigger_seen']='Triggered!' in log
 else:
  lat=np.array([])
  if (d/'latency').stat().st_size:
   l=load(d/'latency');l=l[l[:,1]<=dur]
   lat=l[l[:,4]>0,2]
   r['control_ticks']=len(l)
   r['control_p95_ms']=float(np.percentile(l[:,2],95))
   r['control_hz']=len(l)/dur
 r.update(plan_calls=len(lat),plan_p50_ms=float(np.percentile(lat,50)) if len(lat) else None,plan_p95_ms=float(np.percentile(lat,95)) if len(lat) else None)
 grid=np.searchsorted(s[:,0],t,side='right')
 np.savetxt(d/'coverage50.csv.gz',np.stack((t,np.r_[0,cov][grid]),1),delimiter=',',fmt=['%.2f','%.7f'],header='seconds,coverage_percent')
 return r
for tag in sys.argv[1:]:
 d=H/'runs'/tag
 r=score(d)
 (d/'result.json').write_text(json.dumps(r,indent=2,allow_nan=False))
 print(r,flush=True)
