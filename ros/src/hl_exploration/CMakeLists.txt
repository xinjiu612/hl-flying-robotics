cmake_minimum_required(VERSION 3.10)
project(hl_exploration)
find_package(catkin REQUIRED COMPONENTS roscpp tf2_ros nav_msgs geometry_msgs sensor_msgs
  std_msgs std_srvs visualization_msgs hl_common)
find_package(Eigen3 REQUIRED)
catkin_package()

add_executable(hl_exploration_node
  src/exploration_node.cpp src/episode.cpp src/generator.cpp src/layouts.cpp
  src/reachability.cpp src/sensor.cpp src/world.cpp src/judge.cpp
  src/perlinnoise.cpp src/Quadrotor.cpp src/SO3Control.cpp)
target_compile_features(hl_exploration_node PRIVATE cxx_std_17)
target_compile_options(hl_exploration_node PRIVATE -ffp-contract=off)
target_include_directories(hl_exploration_node PRIVATE include/hl_exploration ${catkin_INCLUDE_DIRS})
target_link_libraries(hl_exploration_node ${catkin_LIBRARIES} Eigen3::Eigen)
add_dependencies(hl_exploration_node ${catkin_EXPORTED_TARGETS})
