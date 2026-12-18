# 2026-12-17: Project status and node graph

## Git state
- Local `main` matched `origin/main`. The `nav2-setup` work was already merged as PR #7.
- The only unpushed work was an unfinished edit to `scan_filter.py` (start of the depth camera work).
- Two teammate branches are not merged yet:
  - `Caleb-grass-code`: `grass_interfaces` (cell-update messages), `grass_robot_node` (marks grid cells under the robot as cut), `blade_switch` (cut level 0 = off to 3 = low).
  - `Vogie4-grass_sim_10`: `grass_msgs` (the same messages under another name) and `grass_plugin` (Gazebo plugin that changes the grass).
  - Both define `GrassCellUpdate`, so the team must pick one package before merging.

## Headless test
Ran `ros2 launch roomba_sensors lawn.launch.py gui:=False show_rviz:=False`.

1. With the unfinished `scan_filter.py`, it crashed on the first scan (`AttributeError: 'ScanFilter' object has no attribute 'pub'`).
   With no scans, slam_toolbox never published the `map` frame. The planner timed out waiting for `map -> base_link`,
   and Nav2's lifecycle manager aborted the whole startup. One crashed node upstream took down everything that depends on its data.
2. With the committed `scan_filter.py`, all Nav2 nodes went active. A goal to (1.0, 0.5) in the `map` frame returned
   `SUCCEEDED`. The robot moved from (0, 0) to about (0.67, 0.23) in odometry coordinates. The difference is the 0.25 m goal
   tolerance plus the offset between the `map` and `odom` frames.

## Node graph

![Node graph](diagrams/node_graph.svg)

```mermaid
flowchart TD
    GZ["Gazebo: fenced lawn + ROSbot XL<br/>lidar, depth camera, IMU, wheels"]
    SF["scan_filter (my code)<br/>/scan -> /scan_filtered, drops hits under 0.2 m"]
    EKF["ekf_node<br/>wheels + IMU -> odom -> base_link"]
    DEP["depth camera<br/>published, not used yet"]
    SLAM["slam_toolbox<br/>/map + map -> odom"]
    NAV["Nav2<br/>plan, follow path, avoid, stop"]
    YOU["Me: goal pose in RViz"]
    COV["coverage nodes<br/>not built yet"]
    GZ --> SF
    GZ --> EKF
    GZ -.-> DEP
    SF --> SLAM
    SF --> NAV
    EKF --> NAV
    SLAM --> NAV
    YOU --> NAV
    COV -.-> NAV
    NAV -- "/cmd_vel" --> GZ
```

### What the robot does right now
1. Spawns on the fenced lawn and sits still.
2. I click a goal pose in RViz.
3. Nav2 plans a path on the SLAM map, drives it, and slows or stops near obstacles. SLAM keeps adding to the map as it moves.
4. It reaches the goal and stops. It does not track where it has been or what is mowed, and it ignores the depth camera.

### Inside the Nav2 box
`bt_navigator` (receives the goal) -> `planner_server` (NavFn, global costmap: SLAM map + lidar + inflation) ->
`controller_server` (MPPI, 3x3 m local costmap) -> `velocity_smoother` -> `collision_monitor` -> `/cmd_vel` -> wheel controller.
`behavior_server` runs recoveries (spin, back up).
There is no separate "movement node": Nav2's controller already drives the wheels. (Later on 2026-12-18, Lakshya's `motion_control` was merged from main and runs with `drive:=roam` or `drive:=pattern`.)

## What each package does

### In our repo

| Package | What it does | Used by `lawn.launch.py`? |
|---|---|---|
| `roomba_sensors` | Main package: `lawn.launch.py`, configs (`nav2_params.yaml`, `my_slam.yaml`, `lawn.rviz`), `scan_filter`. Also older test nodes (`lidar_watch`, `depth_watch`, `sensor_view`, `stop_before_hit`) and other worlds. | Yes: launch file, configs, `scan_filter` |
| `roomba_motion` | `motion_control`: reactive driver (forward, turn away from obstacles, stuck recovery). | No. It would fight Nav2 over `/cmd_vel`. |
| `grass_sim` | Lawn world files plus the grass system (cell grid, chunk spawner, config). | Only the world file `lawn_world_fence.sdf` |

### Installed, not in our repo
- Husarion `rosbot_gazebo`, `rosbot_controller`, `rosbot_localization`: spawn the robot, run the mecanum wheel controller (subscribes to `/cmd_vel`, publishes `odometry/wheels`) and the EKF.
- `ros_gz_bridge`: copies topics between Gazebo and ROS.
- `robot_state_publisher`: publishes where each sensor sits on the robot (TF).
- `slam_toolbox`, Nav2, RViz.

## Gaps found
- Nav2's `odom_topic` is `odom`, but nothing publishes `/odom`. The real odometry topic is `/odometry/filtered`.
- Nothing sends goals except me. This is the job of the coverage tracker and planner.
- The depth camera publishes data that nothing uses.
- Phantom SLAM walls not diagnosed yet. `inflation_radius: 0.7` keeps the robot far from the fence.

## AI help / my work
- AI help: checked git state, ran the headless tests, measured the result, explained the graph and packages.
- My work: the Nav2 configuration fixes and `scan_filter` (see [earlier work](earlier-work.md)).
