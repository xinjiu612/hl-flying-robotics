cmake_minimum_required(VERSION 3.10)
project(hl_exploration)
find_package(catkin REQUIRED COMPONENTS roscpp tf2_ros nav_msgs geometry_msgs sensor_msgs
  std_msgs std_srvs visualization_msgs hl_common quadrotor_msgs)
find_package(Eigen3 REQUIRED)
catkin_package()

add_executable(hl_exploration_node
  src/exploration_node.cpp src/episode.cpp src/generator.cpp src/layouts.cpp
  src/reachability.cpp src/sensor.cpp src/world.cpp src/judge.cpp
  src/perlinnoise.cpp src/Quadrotor.cpp src/SO3Control.cpp)
add_executable(hl_lidar_bridge src/lidar_bridge.cpp)
foreach(node hl_exploration_node hl_lidar_bridge)
  target_compile_features(${node} PRIVATE cxx_std_17)
  target_compile_options(${node} PRIVATE -ffp-contract=off)
  target_include_directories(${node} PRIVATE include/hl_exploration ${catkin_INCLUDE_DIRS})
  target_link_libraries(${node} ${catkin_LIBRARIES} Eigen3::Eigen)
  add_dependencies(${node} ${catkin_EXPORTED_TARGETS})
endforeach()

if(CATKIN_ENABLE_TESTING)
  add_executable(hl_large_map_test EXCLUDE_FROM_ALL test/large_map.cpp)
  target_compile_features(hl_large_map_test PRIVATE cxx_std_17)
  target_compile_options(hl_large_map_test PRIVATE -ffp-contract=off)
  target_include_directories(hl_large_map_test PRIVATE include/hl_exploration)
  target_link_libraries(hl_large_map_test Eigen3::Eigen)
  add_dependencies(tests hl_large_map_test)
  add_test(NAME hl_large_map COMMAND hl_large_map_test)
endif()
