"""Generate a build-only EPIC tree from the pinned, unmodified source."""
from pathlib import Path
import re
base=Path(__file__).resolve().parent
src=base.parents[2]/'third_party/EPIC/src'
dst=base/'build/src'
dst.mkdir(parents=True,exist_ok=True)
shim=(base.parent/'common/shim.hpp').read_text().replace('template<class T>struct KdTreeFLANN {};','')
shim=shim.replace('std::vector<T> points;', 'std::vector<T,Eigen::aligned_allocator<T>> points;\n  Ptr makeShared()const{return std::make_shared<PointCloud<T>>(*this);}')
shim=shim.replace('  template<class T> bool getParam', '''  bool getParam(const std::string& key,std::vector<double>& v)const{
    if(!config.count(key)) return false;
    std::istringstream in(config.at(key));v.clear();double x;while(in>>x)v.push_back(x);return !v.empty();
  }
  template<class T> bool getParam''')
(dst/'epic_shim.hpp').write_text(shim)
G=src/'global_planner'
L=src/'local_planner'
M=G/'lidar_map'
E=G/'exploration_manager'
F=G/'frontier_manager'
P=L/'minco_planner'
A=G/'pointcloud_topo'
B=L/'path_searching'
def cut(s,start,end,repl=''):
    i=s.index(start)
    return s[:i]+repl+s[s.index(end,i):]
def save(path,out):
    f=path.name
    s=path.read_text()
    s=re.sub(r'^\s*#include [<"](ros/|pcl/|pcl_|[a-z]+_msgs/|message_filters/|tf/|opencv|traj_utils/|misc/visualizer|pointcloud_topo/graph_visualizer|lkh_tsp_solver/|omp.h)[^\n]*','',s,flags=re.M)
    s=re.sub(r'^\s*(omp_set_num_threads\(\d+\);|#pragma omp[^\n]*|viz_point\(.*?;|ros::Duration\(1.0\).sleep\(\);)','',s,flags=re.M)
    if f=='geo_utils.hpp':s=s.replace('const Eigen::Vector3d &r)\n        {','const Eigen::Vector3d &r) const\n        {')
    if f=='topo_skeleton_graph.cpp':s=s.replace('getArray3fMap()', 'getVector3fMap()')
    if f=='lidar_map.h':
        s=cut(s,'  void updateCloudMapOdometry','  unique_ptr<LIOInterfaceParam>', '''  void integrate(const pcl::PointCloud<pcl::PointXYZ>& cloud, Eigen::Vector3f pos, Eigen::Vector3f vel);
''')
        s=cut(s,'  typedef message_filters::','  KD_TREE<PointType> ikd_Tree_map;')
    if f=='sim_lio.cpp':
        s=cut(s,'void LIOInterface::updateCloudMapOdometry','  ros::Time start', '''void LIOInterface::integrate(const pcl::PointCloud<pcl::PointXYZ>& cloud,Eigen::Vector3f pos,Eigen::Vector3f vel){
  ld_->map_update=true;
  ld_->lidar_pose_=pos;ld_->lidar_vel_=vel;
  ld_->lidar_q_=Eigen::Quaternionf::Identity();ld_->lidar_cloud_=cloud;
''')
    if f=='ikd_Tree.h':s=s.replace('Multi_Thread_Rebuild_Point_Num 1500','Multi_Thread_Rebuild_Point_Num 2147483647')
    if f=='ikd_Tree.cpp':
        s=re.sub('    pthread_create.*\n.*Multi thread started.*','    rebuild_thread=0;',s)
    if f=='frontier_manager.cpp':
        s=re.sub(r'  auto viz_img = .*?\n  };','',s,flags=re.S)
        s=cut(s,'  cv::Mat img_gap','void FrontierManager::cluster_frts','}\n')
        s=cut(s,'  cv::Mat img_origin','bool FrontierManager::is_fov_edge','}\n')
        s=cut(s,'void FrontierManager::printMemoryCost()', 'FrontierManager::Sphere_PosToIndex','inline void\n')
    if f=='planner_manager.cpp':
        s=s.replace('std::random_device rd;', '').replace('std::mt19937 gen(rd());', 'static std::mt19937 gen(20261230u);')
        s=cut(s,'  pos_sub = nh.subscribe','bool FastPlannerManager::checkTrajVelocity','}\n')
        s=cut(s,'void FastPlannerManager::polyTraj2ROSMsg','void FastPlannerManager::calculateTimelb')
        s=s.replace('  surf_points.reserve(cloud_tmp->points.size());','  if(cloud_tmp->empty())return false;\n  surf_points.reserve(cloud_tmp->points.size());')
    if f=='bubble_astar.cpp':
        s=cut(s,'void BubbleVisualizer::init','void FastSearcher::init')
        s=re.sub(r'vizer\.[a-zA-Z]+\(.*?;','(void)0;',s)
        s=s.replace('while ((ros::Time::now() - start).toSec() < 1e-4)', 'for(int tries=0; tries<32; ++tries)')
    if f=='fast_exploration_manager.cpp':
        s=cut(s,'void FastExplorationManager::goalCallback','double FastExplorationManager::getPathCost')
        s=re.sub(r'planner_manager_->graph_visualizer_->vizTour\(.*?;','(void)0;',s,flags=re.S)
        s=s.replace('solveTSPLKH(', 'isolatedSolve(')
        s=s.replace('viewpoint_reachable_distance[indices[1]]','viewpoint_reachable_distance.at(indices.at(1)-1)')
        s=s.replace('removeNodes(viewpoints);\n    return SUCCEED;', 'removeNodes(viewpoints);\n    updateGoalNode();\n    return SUCCEED;')
        s=s.replace('if (planner_manager_->lidar_map_interface_->getDisToOcc(', 'if (!ed_->global_tour_.empty() && planner_manager_->lidar_map_interface_->getDisToOcc(')
    if f in ('bubble_astar.cpp','parallel_bubble_astar.cpp','topo_skeleton_graph.cpp'):
        s=s.replace('const auto t1 = ros::Time::now();','int steps=0; const auto t1 = ros::Time::now();').replace('ros::Time t1 = ros::Time::now();','int steps=0; ros::Time t1 = ros::Time::now();')
        s=re.sub(r'\(ros::Time::now\(\) - t1\).toSec\(\) > (timeout|time_out|max_time)',r'++steps > 100000 * \1',s)
    out.parent.mkdir(parents=True,exist_ok=True)
    if 'gcopter' not in out.parts:s='#include "compat.hpp"\n'+s
    out.write_text(s)
for pkg,modules in [(M,'ikd_Tree lidar_map_interface sim_lio'),(F,'frontier_manager global_planning raycast'),
    (A,'parallel_bubble_astar historical_odom_graph topo_skeleton_graph bubble_split'),
    (B,'bubble_astar'),(P,'planner_manager'),(E,'fast_exploration_manager'),(L/'Utils/poly_traj','')]:
    for f in (pkg/'include').glob('*/*'):
        if f.suffix in ('.hpp','.h') and f.is_file():save(f,dst/f.parent.name/f.name)
    for name in modules.split():save(pkg/'src'/(name+'.cpp'),dst/(name+'.cpp'))
cfg={}
for line in (E/'config/cave.yaml').read_text().splitlines():
    line=line.split('#')[0].strip()
    if ':' in line:
        key,value=line.split(':',1)
        cfg[key]=value.strip().strip('[]').replace(',',' ')
cfg.update({'lidar_perception/fov_up':35,'lidar_perception/fov_down':-35,'lidar_perception/lidar_pitch':0,
    'lidar_perception/fov_viewpoint_up':35,'lidar_perception/fov_viewpoint_down':-35,
    'lidar_perception/max_ray_length':7,'FrontierManager/update_length':7,
    'FrontierManager/good_observation_trust_length':7,'MaxVelMag':2,'yaw_max_vel':1.57,
    'bubble_astar/resolution_astar':.2,'bubble_astar/allocate_num':1000000,'bubble_astar/lambda_heu':100,
    'bubble_astar/debug':'false','exploration/tsp_dir':'.'})
# Indoor scale overrides selected on the public dev split.
cfg.update({'bubble_topo/bubble_min_radius': 0.43,
 'bubble_astar/safe_distance': 0.395,
 'bubble_topo/min_x': 0.65,
 'bubble_topo/min_y': 0.65,
 'bubble_topo/cube_discrete_size': 0.4,
 'FrontierManager/cell_size': 0.3,
 'FrontierManager/cluster_min_size': 0.6,
 'FrontierManager/cluster_min_radius': 1,
 'FrontierManager/cluster_max_size': 4,
 'FrontierManager/cluster_minmum_point_num': 3,
 'FrontierManager/good_observation_force_trust_length': 2.8,
 'FrontierManager/good_observation_trust_length': 5,
 'ViewpointManager/sample_pillar_min_radius': 0.7,
 'ViewpointManager/sample_pillar_max_radius': 2.9,
 'ViewpointManager/sample_pillar_radius_layer_num': 5,
 'ViewpointManager/sample_pillar_circle_sample_num': 6,
 'ViewpointManager/sample_pillar_min_height': -1.2,
 'ViewpointManager/sample_pillar_max_height': 1.8,
 'DilateRadiusSoft': 0.48,
 'DilateRadiusHard': 0.33,
 'MaxVelMag': 1.45,
 'MaxTiltAngle': 0.26,
 'WeightT': 200,
 'max_traj_len': 6,
 'ViewpointManager/local_tsp_size': 7})
(dst/'params.hpp').write_text('\n'.join(f'nh.config["{k}"]="{v}";' for k,v in cfg.items()))

fsm=(E/'src/fsm_utils.cpp').read_text()
fsm=fsm[fsm.index('int FastExplorationFSM::callExplorationPlanner'):fsm.index('void FastExplorationFSM::triggerCallback')]
fsm=fsm.replace('FastExplorationFSM::','')
fsm=cut(fsm,'    traj_utils::PolyTraj poly_traj_msg;', '    return SUCCEED;')
fsm=fsm.replace('    updateTopoAndGlobalPath();','    expl_manager_->updateGoalNode();')
fsm=fsm.replace('  path_next_goal_tmp.push_back(path_next_goal[0]);','  if(path_next_goal.empty())return FAIL;\n  path_next_goal_tmp.push_back(path_next_goal[0]);')
fsm=fsm.replace('  expl_manager_->ed_->path_next_goal_.swap', '  if(path_next_goal_tmp.size()<2)return FAIL;\n  expl_manager_->ed_->path_next_goal_.swap')
(dst/'call.hpp').write_text(fsm)
