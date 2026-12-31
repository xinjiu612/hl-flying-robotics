from pathlib import Path
import xml.etree.ElementTree as X,sys,numpy as np,yaml,hashlib,json,subprocess,os
B=Path(__file__).resolve().parent/'build'
H=Path(__file__).resolve().parent
F=B/'fuel_ws/src/FUEL'
E=B/'epic_ws/src/EPIC/src'
digests=json.loads((H/'maps.json').read_text())
if not sys.argv[1:] or any(name not in digests for name in sys.argv[1:]):
 sys.exit('Choose one or more maps: '+', '.join(digests))
for name in sys.argv[1:]:
 fuel=name in ['office','office2','office3','pillar']
 path=(F/'uav_simulator' if fuel else E/'MARSIM')/'map_generator/resource'/(name+'.pcd')
 source=H.parents[1]/'assets'/('fuel' if fuel else 'epic')/(name+'.pcd')
 if not source.is_file(): sys.exit('Missing verified map: '+str(source))
 path.parent.mkdir(exist_ok=True,parents=True)
 if path.is_symlink(): path.unlink()
 if path.exists(): sys.exit('Unexpected map in build directory: '+str(path))
 path.symlink_to(source)
 dst=H/'maps'/name
 dst.mkdir(parents=True,exist_ok=True)
 if fuel:
  l=F/'fuel_planner/exploration_manager/launch'
  main=X.parse(l/'exploration.launch')
  a={e.get('name'):e.get('value') for e in main.iter('arg') if not e.get('value','').startswith('$')}
  lo,hi,start=([float(a[k+x]) for x in 'xyz'] for k in ('box_min_','box_max_','init_'))
  sim=X.parse(l/'simulator.xml')
  sim.find('node[@name="map_pub"]').set('args',str(path))
  sim.write(dst/'sim.xml')
  main.findall('include')[-1].set('file',str(dst/'sim.xml'))
  res=.1; horizon=5; vel=2; ray=4.5
 else:
  l=E/'global_planner/exploration_manager'
  cfg=yaml.safe_load((l/'config'/(name+'.yaml')).read_text())
  lo,hi=cfg['box_0/down'],cfg['box_0/up']
  sim=X.parse(E/'MARSIM/mars_drone_sim/launch'/(name+'.launch'))
  start=[float(sim.find('.//arg[@name="init_'+x+'_"]').get('value')) for x in 'xyz']
  main=X.parse(l/'launch'/(name+'.launch'))
  sim=X.parse(l/'launch'/('simulation_'+name+'.launch'))
  sim.getroot().remove(sim.findall('include')[-1])
  if name=='cave':
   # Stagger the map and renderer to avoid transient GPU memory pressure.
   sim.find("include").set("file",str(H/"launch/cave.launch"))
  sim.write(dst/'sim.xml')
  main.findall('include')[-1].set('file',str(dst/'sim.xml'))
  res=.2; vel=cfg['MaxVelMag']; horizon=float(sim.find('arg[@name="sensing_horizon_mid360"]').get('value')); ray=cfg['lidar_perception/max_ray_length']
 main.write(dst/'base.launch')
 main.getroot().remove(main.findall('include')[0])
 main.write(dst/'hl.launch')
 with path.open('rb') as f:
  sha=hashlib.sha256()
  for chunk in iter(lambda:f.read(2**20),b''): sha.update(chunk)
  if sha.hexdigest()!=digests[name]: raise ValueError('Map SHA-256 mismatch: '+name)
  f.seek(0)
  while True:
   s=f.readline().decode().strip()
   assert s
   if s.startswith('POINTS'): count=int(s.split()[1])
   if s.startswith('DATA'): break
  if s=='DATA binary':
   assert path.stat().st_size-f.tell()==12*count
   xyz=np.memmap(path,dtype='<f4',mode='r',offset=f.tell(),shape=(count,3))
  else:
   xyz=np.loadtxt(f,dtype=np.float32)
   assert xyz.shape==(count,3)
  assert np.isfinite(xyz).all()
  xyz.tofile(dst/'xyz')
 dims=np.rint((np.array(hi)-lo)*10).astype(int)
 rec=dict(name=name,source=str(path),sha256=sha.hexdigest(),points=count,xyz_min=xyz.min(0).tolist(),xyz_max=xyz.max(0).tolist(),box_min=lo,box_max=hi,start=start,evaluation_resolution=res,policy_dims=dims.tolist(),policy_voxels=int(dims.prod()),sensor_horizon=horizon,planner_ray=ray,max_vel=vel)
 (dst/'params').write_text(' '.join(map(str,lo+hi+start+[res,horizon,vel]))+'\n')
 rec['reachable']=int(subprocess.check_output([str(H/'build/grid'),str(dst)]))
 rec['mask_sha256']=hashlib.sha256((dst/'mask').read_bytes()).hexdigest()
 (dst/'map.json').write_text(json.dumps(rec,indent=2))
 print(rec,flush=True)
