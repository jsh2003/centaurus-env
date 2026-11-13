# ROS 2 topics of the simulation (Ridgeback R100 + Kinova Gen3)

**Date:** 2026-11-12, approx. 08:55–09:05 (VM clock) · **Host:** `centaurus-poc` · **User:** `eps`
**Start:** `ros2 launch eps_bringup eps_sim.launch.py` with `DISPLAY=:3`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, `CLEARPATH_CONFIG=~/clearpath/robot.yaml`
**State during the recording:** robot idle, nothing commanded, no RViz, no MoveIt. Read-only.
Follow-up checks (cmd_vel publishers, frames, MoveIt): `docs/2026-11-12_sim_checks.md`.

## Summary

- The simulation starts without a crash. Localisation after approx. 5 s, navigation `active` after approx. 2.5 min.
- All 3 controllers are `active`: `platform_velocity_controller`, `joint_state_broadcaster`, `arm_0_joint_trajectory_controller`.
- **110 topics, 41 nodes, 18 actions.** Almost everything is under `/r100_0000/`. The arm has no namespace of its own: the Kinova topics are called `/r100_0000/arm_0_...`.
- **Main problem:** no lidar. `/r100_0000/sensors/lidar2d_0/scan` has 0 publishers and 4 subscribers. Cause: the `lidar2d` block in `~/clearpath/robot.yaml` is commented out. Consequence: AMCL delivers no pose (`amcl_pose` and `particle_cloud` without data) and the costmaps see no obstacles. *(Not relevant for CENTAURUS: Nav2/AMCL are out of scope, §6.3.)*
- The Kinova arm is reachable only through the trajectory controller. There is no gripper, no camera, no MoveIt and no twist or Cartesian controller.

## Problems and gaps

| # | Finding | Effect | Cause / note |
|---|---|---|---|
| 1 | `/r100_0000/sensors/lidar2d_0/scan`: 0 publishers, 4 subscribers, no data | Nav2 runs without a sensor. AMCL cannot localise, obstacles are not detected. | `sensors.lidar2d` in `~/clearpath/robot.yaml` is commented out. Nav2 still expects the scan. |
| 2 | `/r100_0000/amcl_pose` and `/r100_0000/particle_cloud`: no data in 10 s | No map pose. `map → odom` comes only from the static node `/map_to_odom`. | Consequence of #1. AMCL needs scans. |
| 3 | `/r100_0000/sensors/imu_1/data_raw`: 1 publisher but no data in 8 s | Minor, `imu_1/data` delivers approx. 57 Hz. | The bridge probably publishes directly on `data`. Not investigated further. |
| 4 | Kinova: only `arm_0_joint_trajectory_controller` (action `follow_joint_trajectory`) | No gripper topics, no camera/vision topics, no `move_group`, no servo/twist interface | `robot.yaml` has no gripper and no MoveIt element. The MoveIt config is generated (`generate_semantic_description`) but not started. |
| 5 | No separate joint-state topic for the arm | Arm and wheel joints come together on `/r100_0000/platform/joint_states` (`arm_0_joint_1..7` + 4 wheels). No `/joint_states` without namespace. | Clearpath default. Tools that expect `/joint_states` need a remapping. |
| 6 | Arm mount: `robot.yaml` says `parent_link: top_link`, the running model uses `default_mount` | Possible height difference of the arm (see [`2026-11-05_inventory.md`](2026-11-05_inventory.md)) | From the inventory of 2026-11-05; quantified on 12 Nov as 0.28 m, see the checks document |
| 7 | `joy_node`: `Couldn't open joystick /dev/input/ps4` (the only `[ERROR]` in the log) | No gamepad teleop | Expected in simulation, not critical |
| 8 | Gazebo: `failed to open /dev/dri/renderD128 / card0: Permission denied` | Software rendering only, high CPU load | `eps` has no GPU access (groups `render`/`video`) |
| 9 | System load: load approx. 14–15 on 4 vCPU, only approx. 1.3 GiB RAM free | `ros2 topic hz/echo` partly did not respond and had to be killed with `kill -9`. `/clock` only approx. 86 Hz. | The VM is at its limit with the Gazebo GUI and Nav2 |
| 10 | MoveIt warnings: 11 links (e.g. `front_cover_link`, `axle_link`, `imu_1_link`) without collision geometry | Relevant for MoveIt collision checking once MoveIt runs (FR-6) | Ridgeback URDF |
| 11 | Topics outside the namespace: `/clock`, `/diagnostics`, `/parameter_events`, `/rosout`, `/trajectories` | Minor, `/diagnostics` also exists as `/r100_0000/diagnostics` | Nodes `/clock_bridge`, `/cmd_vel_relay`, `/map_to_odom` are started without namespace |

Not checked: the content of `/r100_0000/map` (`echo` did not complete within 10 s; the topic has 1 publisher and 3 subscribers), Gazebo-internal topics (`gz topic -l`) and any motion of the robot.

## Measured data rates (idle)

| Topic | Rate |
|---|---|
| `/clock` | 86.5 Hz |
| `/r100_0000/platform/joint_states` | 15.8 Hz |
| `/r100_0000/dynamic_joint_states` | 14.8 Hz |
| `/r100_0000/arm_0_joint_trajectory_controller/controller_state` | 14.8 Hz |
| `/r100_0000/platform/odom` | 15.7 Hz |
| `/r100_0000/platform/odom/filtered` | 30.2 Hz |
| `/r100_0000/sensors/imu_0/data` | 39.4 Hz |
| `/r100_0000/sensors/imu_0/data_raw` | 39.1 Hz |
| `/r100_0000/sensors/imu_1/data` | 57.1 Hz |
| `/r100_0000/sensors/imu_1/data_raw` | **no data** |
| `/r100_0000/tf` | 12.4 Hz |
| `/r100_0000/local_costmap/costmap` | 1.4 Hz |
| `/r100_0000/global_costmap/costmap` | 0.5 Hz |
| `/r100_0000/diagnostics` | 1.4 Hz |
| `/r100_0000/sensors/lidar2d_0/scan` | **no data (no publisher)** |
| `/r100_0000/amcl_pose` | **no data** |
| `/r100_0000/particle_cloud` | **no data** |

The rates come from one 8–10 s window each under high system load and are indicative only.

## Kinova Gen3 7DOF (`arm_0`)

| Topic | Type | Pub | Sub |
|---|---|---|---|
| `/r100_0000/arm_0_joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | 0 | 1 |
| `/r100_0000/arm_0_joint_trajectory_controller/controller_state` | `control_msgs/msg/JointTrajectoryControllerState` | 1 | 0 |
| `/r100_0000/arm_0_joint_trajectory_controller/transition_event` | `lifecycle_msgs/msg/TransitionEvent` | 1 | 0 |
| `/r100_0000/platform/joint_states` (shared with the wheels) | `sensor_msgs/msg/JointState` | 1 | 1 |
| `/r100_0000/dynamic_joint_states` (shared) | `control_msgs/msg/DynamicJointState` | 1 | 0 |
| `/r100_0000/joint_state_broadcaster/transition_event` | `lifecycle_msgs/msg/TransitionEvent` | 1 | 0 |

**Action:** `/r100_0000/arm_0_joint_trajectory_controller/follow_joint_trajectory` (`control_msgs/action/FollowJointTrajectory`)
**Joints:** `arm_0_joint_1` … `arm_0_joint_7`

## Ridgeback R100 (platform)

### Drive, teleop, odometry

| Topic | Type | Pub | Sub |
|---|---|---|---|
| `/r100_0000/cmd_vel` | `geometry_msgs/msg/TwistStamped` | 3 | 1 |
| `/r100_0000/cmd_vel_nav` | `geometry_msgs/msg/TwistStamped` | 6 | 1 |
| `/r100_0000/cmd_vel_smoothed` | `geometry_msgs/msg/TwistStamped` | 1 | 2 |
| `/r100_0000/cmd_vel_teleop` | `geometry_msgs/msg/TwistStamped` | 0 | 1 |
| `/r100_0000/platform/cmd_vel` | `geometry_msgs/msg/TwistStamped` | 2 | 2 |
| `/r100_0000/platform/emergency_stop` | `std_msgs/msg/Bool` | 0 | 1 |
| `/r100_0000/platform/safety_stop` | `std_msgs/msg/Bool` | 0 | 1 |
| `/r100_0000/platform/joint_states` | `sensor_msgs/msg/JointState` | 1 | 1 |
| `/r100_0000/platform/odom` | `nav_msgs/msg/Odometry` | 1 | 2 |
| `/r100_0000/platform/odom/filtered` | `nav_msgs/msg/Odometry` | 1 | 1 |
| `/r100_0000/platform_velocity_controller/controller_state` | `control_msgs/msg/MecanumDriveControllerState` | 1 | 0 |
| `/r100_0000/platform_velocity_controller/tf_odometry` | `tf2_msgs/msg/TFMessage` | 1 | 0 |
| `/r100_0000/platform_velocity_controller/transition_event` | `lifecycle_msgs/msg/TransitionEvent` | 1 | 0 |
| `/r100_0000/joy_teleop/cmd_vel` | `geometry_msgs/msg/TwistStamped` | 1 | 1 |
| `/r100_0000/joy_teleop/joy` | `sensor_msgs/msg/Joy` | 1 | 1 |
| `/r100_0000/joy_teleop/bt_quality_stop` | `std_msgs/msg/Bool` | 0 | 1 |
| `/r100_0000/rc_teleop/cmd_vel` | `geometry_msgs/msg/TwistStamped` | 0 | 1 |
| `/r100_0000/twist_marker_server/cmd_vel` | `geometry_msgs/msg/TwistStamped` | 1 | 1 |
| `/r100_0000/twist_marker_server/feedback` | `visualization_msgs/msg/InteractiveMarkerFeedback` | 0 | 1 |
| `/r100_0000/twist_marker_server/update` | `visualization_msgs/msg/InteractiveMarkerUpdate` | 1 | 0 |

### Sensors

| Topic | Type | Pub | Sub |
|---|---|---|---|
| `/r100_0000/sensors/imu_0/data` | `sensor_msgs/msg/Imu` | 2 | 1 |
| `/r100_0000/sensors/imu_0/data_raw` | `sensor_msgs/msg/Imu` | 1 | 1 |
| `/r100_0000/sensors/imu_1/data` | `sensor_msgs/msg/Imu` | 1 | 1 |
| `/r100_0000/sensors/imu_1/data_raw` | `sensor_msgs/msg/Imu` | 1 | 0 |
| `/r100_0000/sensors/lidar2d_0/scan` | `sensor_msgs/msg/LaserScan` | **0** | 4 |

### Localisation and map

| Topic | Type | Pub | Sub |
|---|---|---|---|
| `/r100_0000/map` | `nav_msgs/msg/OccupancyGrid` | 1 | 3 |
| `/r100_0000/amcl_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | 1 | 0 |
| `/r100_0000/particle_cloud` | `nav2_msgs/msg/ParticleCloud` | 1 | 0 |
| `/r100_0000/initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | 0 | 1 |
| `/r100_0000/set_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | 0 | 1 |
| `/r100_0000/amcl/transition_event` | `lifecycle_msgs/msg/TransitionEvent` | 1 | 0 |
| `/r100_0000/map_server/transition_event` | `lifecycle_msgs/msg/TransitionEvent` | 1 | 0 |

### Nav2

| Topic | Type | Pub | Sub |
|---|---|---|---|
| `/r100_0000/goal_pose` | `geometry_msgs/msg/PoseStamped` | 0 | 1 |
| `/r100_0000/plan` | `nav_msgs/msg/Path` | 2 | 0 |
| `/r100_0000/plan_smoothed` | `nav_msgs/msg/Path` | 1 | 0 |
| `/r100_0000/transformed_global_plan` | `nav_msgs/msg/Path` | 1 | 0 |
| `/r100_0000/optimal_trajectory` | `nav_msgs/msg/Path` | 1 | 0 |
| `/r100_0000/speed_limit` | `nav2_msgs/msg/SpeedLimit` | 1 | 1 |
| `/r100_0000/controller_selector` | `std_msgs/msg/String` | 0 | 2 |
| `/r100_0000/planner_selector` | `std_msgs/msg/String` | 0 | 2 |
| `/r100_0000/preempt_teleop` | `std_msgs/msg/Empty` | 0 | 1 |
| `/r100_0000/behavior_tree_log` | `nav2_msgs/msg/BehaviorTreeLog` | 2 | 0 |
| `/r100_0000/route_graph` | `visualization_msgs/msg/MarkerArray` | 1 | 0 |
| `/r100_0000/dock_pose` | `geometry_msgs/msg/PoseStamped` | 1 | 0 |
| `/r100_0000/filtered_dock_pose` | `geometry_msgs/msg/PoseStamped` | 1 | 0 |
| `/r100_0000/staging_pose` | `geometry_msgs/msg/PoseStamped` | 1 | 0 |
| `/r100_0000/docking_trajectory` | `nav_msgs/msg/Path` | 1 | 0 |
| `/r100_0000/bond` | `bond/msg/Status` | 24 | 24 |
| `/r100_0000/{behavior_server,bt_navigator,controller_server,docking_server,planner_server,route_server,smoother_server,velocity_smoother,waypoint_follower}/transition_event` | `lifecycle_msgs/msg/TransitionEvent` | 1 each | 0 |

### Costmaps

Global costmap (`/r100_0000/global_costmap/...`) with the layers `static_layer` and `obstacle_layer`. Local costmap (`/r100_0000/local_costmap/...`) with `static_layer` and `voxel_layer`.

| Topic pattern | Type |
|---|---|
| `<costmap>/costmap`, `<costmap>/<layer>` | `nav_msgs/msg/OccupancyGrid` |
| `<costmap>/costmap_updates`, `<costmap>/<layer>_updates` | `map_msgs/msg/OccupancyGridUpdate` |
| `<costmap>/costmap_raw`, `<costmap>/<layer>_raw` | `nav2_msgs/msg/Costmap` |
| `<costmap>/costmap_raw_updates`, `<costmap>/<layer>_raw_updates` | `nav2_msgs/msg/CostmapUpdate` |
| `<costmap>/footprint` (0 pub) | `geometry_msgs/msg/Polygon` |
| `<costmap>/published_footprint` | `geometry_msgs/msg/PolygonStamped` |
| `<costmap>/<costmap>/transition_event` | `lifecycle_msgs/msg/TransitionEvent` |
| `/r100_0000/local_costmap/voxel_grid` | `nav2_msgs/msg/VoxelGrid` |
| `/r100_0000/local_costmap/clearing_endpoints` | `sensor_msgs/msg/PointCloud2` |

The obstacle and voxel layers receive no sensor data because of #1.

## Shared topics (TF, description, system)

| Topic | Type | Pub | Sub |
|---|---|---|---|
| `/r100_0000/tf` | `tf2_msgs/msg/TFMessage` | 5 | 10 |
| `/r100_0000/tf_static` | `tf2_msgs/msg/TFMessage` | 3 | 10 |
| `/r100_0000/robot_description` | `std_msgs/msg/String` | 1 | 1 |
| `/r100_0000/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 4 | 0 |
| `/r100_0000/controller_manager/activity` | `controller_manager_msgs/msg/ControllerManagerActivity` | 1 | 0 |
| `/r100_0000/controller_manager/{introspection_data,statistics}/{full,names,values}` | `pal_statistics_msgs/msg/Statistics*` | 1 each | 0 |
| `/clock` | `rosgraph_msgs/msg/Clock` | 1 | 36 |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 2 | 0 |
| `/trajectories` | `visualization_msgs/msg/MarkerArray` | 1 | 0 |
| `/parameter_events` | `rcl_interfaces/msg/ParameterEvent` | 39 | 43 |
| `/rosout` | `rcl_interfaces/msg/Log` | 42 | 0 |

## Actions (18)

- **Arm:** `/r100_0000/arm_0_joint_trajectory_controller/follow_joint_trajectory` (`control_msgs/action/FollowJointTrajectory`)
- **Nav2 (`nav2_msgs/action/*`):** `navigate_to_pose`, `navigate_through_poses`, `follow_path`, `follow_waypoints`, `follow_gps_waypoints`, `compute_path_to_pose`, `compute_path_through_poses`, `compute_route`, `compute_and_track_route`, `smooth_path`, `spin`, `backup`, `drive_on_heading`, `wait`, `assisted_teleop`, `dock_robot`, `undock_robot` (all under `/r100_0000/`)

## Nodes (41)

`/clock_bridge`, `/cmd_vel_relay`, `/map_to_odom` and under `/r100_0000/`: `amcl`, `arm_0_joint_trajectory_controller`, `behavior_server`, `bt_navigator`, `bt_navigator_navigate_through_poses_rclcpp_node`, `bt_navigator_navigate_to_pose_rclcpp_node`, `cmd_vel_bridge`, `collision_monitor`, `controller_manager`, `controller_server`, `docking_server`, `ekf_node`, `global_costmap/global_costmap`, `gz_ros_control`, `imu_0_gz_bridge`, `imu_1_static_tf`, `imu_filter_madgwick`, `joint_state_broadcaster`, `joy_node`, `lifecycle_manager_localization`, `lifecycle_manager_navigation`, `local_costmap/local_costmap`, `map_server`, `odom_base_tf_bridge`, `planner_server`, `platform_velocity_controller`, `robot_state_publisher`, `route_server`, `sensors/imu_1_gz_bridge`, `smoother_server`, `teleop_twist_joy_node`, 3× `transform_listener_impl_*`, `twist_mux`, `twist_server_node`, `velocity_smoother`, `waypoint_follower`.

## Recommendations of the recording (and the CENTAURUS decision)

1. Re-enable the `lidar2d` block in `~/clearpath/robot.yaml` and rerun the Clearpath generator. *Decision 12 Nov: not done — Nav2/AMCL are out of scope (§6.3) and the lidar would only add load.*
2. If a gripper or MoveIt is needed, add both to `robot.yaml` (`gripper`, `moveit`) or check `launch_moveit:=true`. *(MoveIt gate 13 Nov; gripper out of scope.)*
3. Clarify the mount link (`top_link` vs `default_mount`). *(Open, 0.28 m, see the checks document.)*
4. If possible, add `eps` to the groups `render` and `video` so Gazebo uses the GPU and the load drops.
