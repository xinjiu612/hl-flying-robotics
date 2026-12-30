# Third-party licenses

The [MIT license](LICENSE) covers the original HL policies, runners and wrappers.
Bundled dependencies and adaptations retain their own terms. The simulator includes GPL-covered code.

## Simulation and visualization

- [EGO-Planner](https://github.com/ZJU-FAST-Lab/ego-planner/tree/bfda51284c8c1b476043255a8145ef925a3778a5) supplies the SO(3) controller, quadrotor dynamics, grid traversal, map generation and ROS utilities. The native port uses a fixed-step loop, a standalone sensor interface and seeded maps. ROS includes adapted RViz settings and a Hummingbird mesh reserialized for OGRE. The upstream root license is GPL-3.0. Copies are in [Python](python/cpp/core/LICENSE) and [ROS](ros/src/uav_simulator/LICENSE).
- [QuadRace](https://github.com/tudelft/optimal_quad_control_RL/tree/6e324cde61a89e4de14ede6ffc75566e4365fde2) supplies the racing dynamics and reference course. Copyright 2026 TU Delft. The MIT notices accompany the [native dynamics](python/cpp/core/physics/racing/LICENSE) and [ROS dynamics](ros/src/hl_racing/include/hl_racing/physics/racing/LICENSE). No trained baseline is bundled.
- [YOPO](https://github.com/TJU-Aerial-Robotics/YOPO/tree/bd8a7f91953cfef9f1aa9a48d7ff0ab7bceee132) supplies the unmodified forest point cloud `python/cpp/tree.ply` from `Simulator/src/pointcloud/tree.ply`. Copyright 2024 TJU-Aerial-Robotics, Tianjin University. See the [MIT notice](python/cpp/core/LICENSE.YOPO).
- The native build includes a subset of Eigen 3.4.0 and defines `EIGEN_MPL2_ONLY`. See the [MPL 2.0 text](python/cpp/eigen/COPYING.MPL2), [licensing notes](python/cpp/eigen/COPYING.README) and individual header notices.

## ROS packages

The following declarations come from the bundled package manifests in `ros/src/uav_simulator`.

| Packages | Authors credited in manifests | License |
|---|---|---|
| `so3_control`, `so3_quadrotor_simulator`, `quadrotor_msgs` | Kartik Mohta | BSD |
| `odom_visualization`, `pose_utils` | Shaojie Shen | BSD |
| `uav_utils` | LIU Tianbo | [LGPL-3.0](ros/src/uav_simulator/uav_utils/LICENSE) |
| `map_generator`, `mockamap` | bzhouai, William.Wu | GPL-3.0 |

The original EGO map generator manifest leaves the license unspecified. The port records the upstream project's GPL-3.0 terms.
The BSD manifests do not specify a clause count. The Perlin noise sources retain Ken Perlin's 2002 attribution.
The [exploration simulator](ros/src/hl_exploration/LICENSE) includes GPL-3.0 code alongside the MIT-licensed original HL components.
ROS, RViz, system libraries, NumPy and Matplotlib are installed separately.
