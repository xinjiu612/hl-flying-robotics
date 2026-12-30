# ROS1 Noetic

Use Ubuntu 20.04 with Noetic desktop-full, Eigen, Armadillo, Boost and build-essential.
From this directory, run the following in Bash.

```bash
source /opt/ros/noetic/setup.bash
catkin_make -j4 && source devel/setup.bash
roslaunch hl_planner run_in_sim.launch policy:=lidar_perf map_type:=forest
```

Click **2D Nav Goal** to fly. Stop the launch before starting another task.
See the [quickstart](../README.md) for all four launches. Append `rviz:=false` for headless use.
Run `scripts/smoke_test.sh dynamic_lidar_perf open` for one flight or `scripts/smoke_test.sh` for the full suite.
