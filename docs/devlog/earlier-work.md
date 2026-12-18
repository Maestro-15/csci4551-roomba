# Earlier work (before 2026-12-17)

Reconstructed from my tutoring sessions with Claude. Dates are approximate; details are from the notes kept at the time.

## 1. Running ROS 2 Jazzy natively on a Mac (Apple Silicon, 8 GB)
- ROS 2 Jazzy installed with pixi and RoboStack in `~/ros2_jazzy`. Each terminal needs:
  `pixi shell`, then `cd` to the project, then `source install/local_setup.zsh`.
- Gazebo Harmonic on macOS runs the server (`gz sim -s`) and the window (`gz sim -g`) as separate processes, which is why
  `lawn.launch.py` starts `gz sim -g` itself on a Mac.
- Middleware is Zenoh (`rmw_zenoh_cpp`). Every terminal must use the same middleware or nodes can't see each other.
- The depth camera was reduced to 10 fps to fit in 8 GB of RAM.
- Node logs are in `~/.ros/log/`.

### Dark Gazebo window
The Gazebo window looked much darker than the same scene in screenshots. Measured: sky brightness 179 in the window
vs 218 in Gazebo's own screenshot. Cause: on macOS, Gazebo draws with Metal, and the GUI skipped the linear-to-sRGB
color conversion. The OpenGL backend could not load on this Mac. Fix: a patched build of Gazebo's `MinimalScene` GUI plugin
(sky 218 in the test).
An earlier guess blamed the camera position and grass texture. That was wrong, and the measurement showed it.

## 2. Lawn world
- `grass_sim/worlds/lawn_world/lawn_world.sdf`: heightmap size changed to `8 8 0.25` (8 x 8 m, 0.25 m height range); ambient light raised from 0.4 to 0.7.
- `lawn_world_fence.sdf`: the same lawn with a 1 m fence. Used by `lawn.launch.py`.
- Robot spawns at z = 0.4 so it drops onto the terrain instead of spawning inside it.
- Steepest slope on the lawn is about 8°.

## 3. How the pieces connect: TF chain
`map -> odom -> base_link -> sensors`
- `slam_toolbox` publishes `map -> odom` (corrects drift using the lidar).
- `ekf_node` (robot_localization) publishes `odom -> base_link` from wheel odometry (vx, vy, yaw rate) and the IMU (yaw, yaw rate),
  with `two_d_mode: true`. So the IMU already reaches SLAM indirectly, through odometry.
- `robot_state_publisher` publishes the fixed sensor positions. The ROSbot XL has no `base_footprint`; the lidar frame is `laser`.
- slam_toolbox itself only takes a 2D scan plus TF.

## 4. Nav2 setup
Started with `navigation_launch.py` (no AMCL or map_server, because SLAM provides the map).
Chain: `bt_navigator` -> `planner_server` (NavFn, global costmap) -> `controller_server` (MPPI, 3 x 3 m local costmap)
-> `velocity_smoother` -> `collision_monitor` -> `/cmd_vel`. `behavior_server` runs recoveries.

### Problems and fixes

| Symptom | Cause | Fix (mine) |
|---|---|---|
| `/cmd_vel` had two message types | `docking_server` published `Twist` because `enable_stamped_cmd_vel` defaults to false per node; the robot expects `TwistStamped` | `enable_stamped_cmd_vel: true` under `docking_server` |
| Robot spun / wouldn't approach; collision_monitor warnings | Config used `base_footprint`, which doesn't exist on the ROSbot XL | Changed every `base_frame_id` to `base_link` |
| Collision monitor stopped the robot from moving at all | The lidar hits the robot's own camera mount: about 103 beams within 0.2 m | Wrote `scan_filter` (below) |
| Planner: "Failed to create plan" | `scan_filter` wasn't running, so no map; collision_monitor had `type` and `topic` swapped | Started the filter; fixed the two keys |
| Controller: "Failed to make progress" | The installed `lawn.launch.py` was a stale copy without `scan_filter` | Rebuild: `colcon build --symlink-install --packages-select roomba_sensors` |

Lesson on the last row: ROS runs the *installed* copy of a package. After adding a node or launch file, rebuild so the install folder is up to date.

## 5. `scan_filter` (my first node)
Subscribes to `/scan`, sets every range under `MIN_RANGE = 0.2 m` to infinity, publishes `/scan_filtered`.
0.2 m was measured with RViz's measure tool. SLAM, both costmaps and the collision monitor now read `/scan_filtered`.

Things I learned writing it:
- Reusing the incoming `msg` keeps its header (timestamp and `frame_id: laser`), which TF needs to place the scan.
- The subscriber uses `qos_profile_sensor_data` (best effort). Rule: a best-effort subscriber works with any publisher,
  and a reliable publisher works with any subscriber.
- `ros2 run` takes a package name and the command name from `setup.py` (`scan_filter`), not a file path.
  The command name and the Python file name must line up in `setup.py`'s `entry_points`.
- A new terminal must be sourced, or ROS says "Package not found".

## 6. Phantom SLAM walls (not solved yet)
The flat lidar scan hits the ground when the ground ahead rises or the robot tilts.
The fake wall appears at about distance = height / tan(angle); on this lawn that's about 1.07 m ahead.
Ideas: watch `/scan_filtered` together with `/imu/data` to confirm; shorter `max_laser_range`; drop scans taken while tilted;
or use the depth camera to veto ground hits (see [depth camera entry](2026-12-17_depth-camera-into-slam.md)).

## 7. Costmap and mowing near walls (not done yet)
Current values keep the robot far from walls (`robot_radius 0.25`, `inflation_radius 0.7`, `cost_scaling_factor 3.0`).
Ideas: a polygon footprint, smaller inflation radius, larger cost scaling factor, a collision_monitor slowdown zone,
and a slow perimeter pass to cut next to the fence.

## 8. Coverage plan
- Node 1, `coverage_tracker`: reads the robot pose from TF (`map -> base_link`) and `/map`, and produces a `/mowed` grid and the percent mowed.
- Node 2, `coverage_planner`: reads the global costmap, `/mowed` and TF, picks the next goal, and sends it to Nav2 with `nav2_simple_commander.BasicNavigator`.
- Milestones: tracker, greedy planner (nearest unmowed cell), lanes, stopping rule.
- Spinning the stereo camera to see more was considered and advised against.

## AI help / my work
- AI help: environment setup, Gazebo brightness patch, explanations of TF, EKF, Nav2, QoS and SLAM, diagnosis of the failures above.
- My work: world edits, all `nav2_params.yaml` and `my_slam.yaml` fixes, `scan_filter`, launch file changes, merging to main (PR #7).
