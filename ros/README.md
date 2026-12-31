# ROS1 Noetic

Use Ubuntu 20.04 with Noetic desktop-full, Eigen, Armadillo, Boost and build-essential.
From this directory, run the following in Bash.

```bash
source /opt/ros/noetic/setup.bash
catkin_make -j4 && source devel/setup.bash
roslaunch hl_planner run_in_sim_dynamic.launch policy:=dynamic_lidar_compact map_type:=forest
```

Click **2D Nav Goal** to fly. Stop the launch before starting another task.
For the built-in demos, append `rviz:=false` for headless use.
Run `scripts/smoke_test.sh dynamic_lidar_perf open` for one flight or `scripts/smoke_test.sh` for the full suite.

Dynamic avoidance defaults to 4 m/s with eight cylinders moving at 2.5 m/s.
For external EPIC simulation, start MARSIM without another planner, then run
`roslaunch hl_exploration lidar_bridge.launch map:=cave policy:=lidar_perf`.
Select `factory`, `garage` or `cave` and trigger with **2D Nav Goal**.
The bridge takes world-frame XYZ clouds and odometry and publishes position commands.
The external simulator and maps are separate from the built-in procedural demos.
