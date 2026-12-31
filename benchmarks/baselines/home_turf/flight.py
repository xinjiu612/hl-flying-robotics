import rospy,sys,time,os,json,subprocess as sp,signal,socket,re,shutil
from pathlib import Path
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rospy.msg import AnyMsg
H=Path(__file__).resolve().parent
name,method,tag,deadline=sys.argv[1:5]
deadline=float(deadline)
root=H/'maps'/name
meta=json.loads((root/'map.json').read_text())
out=H/'runs'/tag
out.mkdir(parents=True,exist_ok=False)
os.chdir(out)
os.environ['ROS_LOG_DIR']=str(out/'ros')
os.environ['ROS_HOME']=str(out/'ros_home')
Path('ros_home').mkdir()
fuel=meta['evaluation_resolution']==.1
base=method=='base'
port=int(os.environ['ROS_MASTER_URI'].split(':')[-1])
def gpu():
 return sp.check_output(['nvidia-smi','--query-compute-apps=pid,process_name','--format=csv,noheader'],text=True)
children={}
def start(key,*args):
 children[key]=sp.Popen(args,stdout=open(key+'.log','w'),stderr=sp.STDOUT,start_new_session=True)
def stop():
 for p in reversed(list(children.values())):
  if p.poll() is None:p.send_signal(signal.SIGINT)
 for p in reversed(list(children.values())):
  try:p.wait(timeout=14)
  except sp.TimeoutExpired:os.killpg(p.pid,signal.SIGTERM);p.wait(timeout=10)
def tail():
 with open('launch.log','rb') as f:
  f.seek(max(0,os.stat('launch.log').st_size-20000))
  return f.read().decode(errors='replace')
def run():
 if gpu().strip():
  raise RuntimeError("GPU is busy. Use an idle renderer.")
 Path('gpu_before').write_bytes(sp.check_output(['nvidia-smi']))
 launch=root/('base.launch' if base else 'hl.launch')
 import xml.etree.ElementTree as X
 xml=X.parse(launch)
 if base:
  pkg='exploration_manager' if fuel else 'epic_planner'
  f=Path(sp.check_output(['rospack','find',pkg],text=True).strip())/'launch/algorithm.xml'
  Path('tsp').mkdir()
  Path('algorithm.xml').write_text(f.read_text().replace('$(find lkh_tsp_solver)/resource',str(out/'tsp')))
  xml.findall('include')[0].set('file',str(out/'algorithm.xml'))
 xml.write('flight.launch')
 start('launch','stdbuf','-oL','-eL','roslaunch','--port',str(port),str(out/'flight.launch'))
 for i in range(150):
  try:
   with socket.create_connection(('127.0.0.1',port),.2):break
  except OSError:time.sleep(.1)
  if children['launch'].poll()!=None:return 'launch_failure'
 start('eval',str(H/'build/eval'),str(root))
 if not base:start('hl',str(H/'build'/method),str(root),str(meta['planner_ray']))
 rospy.init_node('protocol',disable_signals=True)
 pub=rospy.Publisher('/move_base_simple/goal',PoseStamped,queue_size=2)
 count=[0,0]
 def observe(m,k):count[k]+=1
 sub=rospy.Subscriber('/planning/pos_cmd',AnyMsg,observe,0)
 sub2=rospy.Subscriber('/planning/bspline' if fuel else '/planning/trajectory',AnyMsg,observe,1)
 t0=time.monotonic()
 while True:
  if any(p.poll()!=None for p in children.values()):return 'startup_exit'
  if 'process has died' in tail():return 'startup_node_died'
  if Path('eval_ready').exists() and (base or Path('hl_ready').exists()) and pub.get_num_connections()>=(2 if base else 3):break
  if time.monotonic()-t0>120:return 'startup_timeout'
  time.sleep(.1)
 time.sleep(8)
 Path('gpu_live').write_bytes(sp.check_output(['nvidia-smi']))
 Path('topics').write_text(str(rospy.get_published_topics()))
 if 'python' in gpu().lower():return 'gpu_busy'
 if base and 'wait for trigger' not in tail().lower():print('check trigger status',flush=True)
 m=PoseStamped();m.header.frame_id='world';m.pose.position.x=1;m.pose.position.z=1;m.pose.orientation.w=1
 count[:]=[0,0];m.header.stamp=rospy.Time.now();pub.publish(m)
 t=time.monotonic();print('trigger',m.header.stamp.to_sec(),flush=True)
 last=-1
 while True:
  dt=time.monotonic()-t
  if dt>=deadline:return 'deadline'
  if int(dt/10)>last:
   last=int(dt/10)
   print(round(dt,2),count,flush=True)
   if 'python' in gpu().lower():return 'gpu_conflict'
  if any(p.poll()!=None for p in children.values()):return 'process_exit'
  s=tail()
  if 'process has died' in s:return 'node_died'
  if base and ('finish exploration.' in s or 'Finished.' in s or ' to FINISH' in s):return 'fsm_finish'
  if dt>8 and base and not count[1] and 'Triggered!' not in Path('launch.log').read_text(errors='replace'):return 'missed_trigger'
  time.sleep(.08)
try:
 status=run()
 print(status,flush=True)
 Path('status.json').write_text(json.dumps(dict(name=name,method=method,status=status,stop=time.time(),deadline=deadline,tag=tag)))
finally:
 stop()
