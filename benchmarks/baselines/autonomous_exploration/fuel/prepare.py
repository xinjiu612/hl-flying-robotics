"""Derive a build-only copy. Keep the upstream snapshot immutable."""
from pathlib import Path
import re, xml.etree.ElementTree as ET
base=Path(__file__).resolve().parent
src=base.parents[2]/'third_party/FUEL/fuel_planner'
dst=base/'build/src'
dst.mkdir(parents=True,exist_ok=True)
sources='''plan_env/sdf_map plan_env/edt_environment plan_env/raycast
active_perception/frontier_finder active_perception/graph_node active_perception/perception_utils
path_searching/astar2 path_searching/kinodynamic_astar plan_manage/planner_manager
bspline/non_uniform_bspline bspline_opt/bspline_optimizer poly_traj/polynomial_traj
exploration_manager/fast_exploration_manager'''.split()
def save(file,out):
    s=file.read_text()
    s=re.sub(r'^#include [<"](ros/|pcl/|pcl_conversions/|geometry_msgs/|visualization_msgs/|bspline/Bspline|lkh_tsp_solver/|plan_env/map_ros)[^\n]*','',s,flags=re.M)
    if file.name=='sdf_map.cpp':
        s=s.replace('mr_.reset(new MapROS);','').replace('mr_->local_updated_ = true;','')
        s=re.sub(r'  mr_->setMap\(this\);.*?mr_->init\(\);','',s,flags=re.S)
        # The upstream reverse raycaster omits the terminal camera cell.
        # A stationary snapped start otherwise remains unknown forever.
        s=s.replace('md_->raycast_num_ += 1;', '''md_->raycast_num_ += 1;
  Eigen::Vector3i sensor_id;
  posToIndex(camera_pos,sensor_id);
  if (isInMap(sensor_id)) setCacheOccupancy(toAddress(sensor_id),0);''')
        s=s.replace('int idx_inf = toAddress(inf_pt);','if (!isInMap(inf_pt)) continue;\n            int idx_inf = toAddress(inf_pt);')
        s=s.replace('setCacheOccupancy(toAddress(idx), 0);','if(isInMap(idx)) setCacheOccupancy(toAddress(idx), 0);')
    if file.name=='sdf_map.h':
        s=s.replace('  unique_ptr<MapROS> mr_;','').replace('private:\n  void clearAndInflateLocalMap();','  void clearAndInflateLocalMap();\nprivate:')
    if file.name=='frontier_finder.cpp':
        s=s.replace('frontier_flag_[adr] == 1 || !edt_env_->sdf_map_->isInBox(nbr)','!edt_env_->sdf_map_->isInMap(nbr) || !edt_env_->sdf_map_->isInBox(nbr) || frontier_flag_[adr] == 1')
        s=s.replace('if (frontier_flag_[toadr(cur)]','if (edt_env_->sdf_map_->isInMap(cur) && frontier_flag_[toadr(cur)]')
    if file.name=='planner_manager.cpp':
        s=s[:s.index('  if (use_topo_path)')]+'}\n\n'+s[s.index('void FastPlannerManager::setGlobalWaypoints'):]
    if file.name=='fast_exploration_manager.cpp':
        s=s.replace('solveTSPLKH(', 'isolatedSolve(')
    if file.name=='astar2.cpp':
        s=s.replace('if ((ros::Time::now() - t1).toSec() > max_search_time_)','if (iter_num_ >= int(std::lround(250000 * max_search_time_)))')
    if file.name=='bspline_optimizer.cpp':
        s=s.replace('opt.set_maxtime(max_iteration_time_[max_time_id_]);','// Deterministic termination by upstream evaluation count.')
    out.parent.mkdir(parents=True,exist_ok=True)
    out.write_text('#include "shim.hpp"\n'+s)
for pkg in set(x.split('/')[0] for x in sources):
    for header in (src/pkg/'include').glob('*/*'):
        if header.is_file(): save(header,dst/pkg/header.name)
for source in sources:
    pkg,name=source.split('/')
    save(src/pkg/'src'/(name+'.cpp'),dst/(name+'.cpp'))
cfg={}
for p in ET.parse(src/'exploration_manager/launch/algorithm.xml').iter('param'):
    key,value=p.get('name'),p.get('value','')
    if 'max_vel' in value: value='2.0'
    if 'max_acc' in value: value='3.0'
    if '$' not in value:cfg[key]=value
cfg.update({'sdf_map/resolution':.1,'sdf_map/ground_height':0,'sdf_map/max_ray_length':7,
 'sdf_map/obstacles_inflation':.299,'exploration/yd':1.57,'exploration/ydd':1.57,
 'manager/max_yawdot':1.57,'exploration/tsp_dir':'.','perception_utils/top_angle':.51238946,
 'perception_utils/left_angle':.78539816,'perception_utils/right_angle':.78539816,
 'perception_utils/max_dist':7,'frontier/candidate_dphi':.261799388})
# Indoor scale overrides selected on the public dev split.
cfg.update({'sdf_map/obstacles_inflation': 0.399,
 'frontier/candidate_rmin': 1,
 'frontier/cluster_size_xy': 3.5,
 'frontier/cluster_min': 140,
 'frontier/min_visib_num': 18,
 'astar/max_search_time': 0.000256,
 'manager/max_vel': 1.5,
 'search/max_vel': 1.5,
 'optimization/max_vel': 1.5,
 'bspline/limit_vel': 1.5,
 'exploration/vm': 1.5,
 'manager/max_acc': 2.2,
 'search/max_acc': 2.2,
 'optimization/max_acc': 2.2,
 'bspline/limit_acc': 2.2,
 'exploration/am': 2.2})
(dst/'params.hpp').write_text('\n'.join(f'nh.config["{k}"]="{v}";' for k,v in cfg.items()))
