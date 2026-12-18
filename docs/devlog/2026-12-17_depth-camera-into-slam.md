# 2026-12-17: Adding the depth camera to SLAM

## Goal
Use the OAK stereo depth camera to stop the lidar from putting phantom walls into the SLAM map.

## Constraint: slam_toolbox reads one LaserScan
slam_toolbox subscribes to exactly one topic (`scan_topic: /scan_filtered`), and it must be a `sensor_msgs/LaserScan`.
It cannot read a `PointCloud2`. So "depth into SLAM" does not mean adding a second sensor to SLAM.
It means **using the depth camera to decide which lidar beams to trust** before they reach `/scan_filtered`.

Why not feed SLAM the depth camera alone? The camera covers only 60° and sees from 1.0 m to 12 m.
The lidar covers 360°. Scan matching needs as much of the surroundings as possible.

## Idea: depth veto
A phantom wall is a lidar beam hitting ground that rises into the lidar's flat scan plane.
- Ground hits sit at about **0 m** above the lidar plane, with nothing above them at that range.
- The fence is **1.0 m** tall, so the depth camera sees points well above the lidar plane.

So: turn the depth point cloud into a scan that only counts points in a height band **above** the lidar plane.
If the lidar reports a hit but the depth scan sees nothing tall at that bearing and range, drop the beam.

## Steps
0. Fix `scan_filter.py` so it publishes `/scan_filtered` again, and remove its `/depth_scan` publisher.
1. Add `pointcloud_to_laserscan` to `lawn.launch.py`: `/oak/stereo/depth/points` -> `/depth_scan`.
2. In `scan_filter`, subscribe to `/depth_scan` and veto lidar beams (rule below).
3. Test on the slope where phantom walls appeared; compare `/scan` and `/scan_filtered` in RViz.

### Step 1 node settings and why

| Parameter | Value | Why |
|---|---|---|
| `cloud_in` remap | `/oak/stereo/depth/points` | Gazebo's depth camera point cloud |
| `scan` remap | `/depth_scan` | Output topic |
| `target_frame` | `laser` | Same frame as the lidar, so bearings line up. A frame name, not a topic (`/depth_scan`) or message type (`LaserScan`), and no leading `/`. |
| `angle_min`, `angle_max`, `angle_increment` | -π, π, 0.002095 rad | Same as the lidar (3000 beams), so `depth.ranges[i]` and `scan.ranges[i]` point the same way. Radians, not degrees. |
| `min_height`, `max_height` | to be chosen | Measured from the lidar plane. See camera geometry below. |
| `range_min`, `range_max` | about 0.5-1.0, 12.0 | Camera's real limits are 1.0 m and 12 m (`min_dist`, `max_dist` in `luxonis_depthai.urdf.xacro`). |
| `use_inf` | `True` | "No point" is reported as infinity |

Test result with `target_frame: laser`, lidar angles and `min_height: 0.15`: about 9 Hz, saw the fence 3.44 m ahead.

### Surprise: the lidar frame points backward
TF showed `base_link -> laser` has **yaw = 180°**. So in `/scan` and `/depth_scan`, the robot's **front is at ±180°**,
and the camera's 60° covers lidar angles where |θ| > 150°.
This also explains the lidar self-hits at -5° to 15° in the laser frame: they come from the camera mount just **behind** the lidar.

## Camera view geometry (how the numbers were found)

![Camera view at 1 m](diagrams/camera_view_at_1m.svg)

At distance r ahead, the camera sees heights from **0.11 - 0.32·r** to **0.11 + 0.32·r** above the lidar plane.

- **0.11 m**: how much higher the camera is than the lidar. From `ros2 run tf2_ros tf2_echo laser oak_rgb_camera_frame` (z = 0.111, no tilt).
- **0.32**: how fast the view spreads up and down. The xacro gives `fov = 60°` (horizontal, Gazebo convention) and a 1280 x 720 image.
  Vertical half-angle: tan(30°) x 720/1280 = 0.577 x 0.5625 = 0.325 = tan(18°).
- At **r = 1 m**: band is -0.21 m to +0.43 m. A `min_height` of 0.5 would make a fence 1 m away invisible,
  and the veto would wrongly delete real fence beams. `min_height` must be above ground hits (about 0 m) and below 0.43 m.
- Check against real data: the point cloud's heights ranged from -0.28 m to 0.96 m at distances of about 0.8-4 m, which fits.
- Assumptions: square pixels (true in Gazebo), robot level. On the 8° slope the view tilts, so leave margin.

## Step 2 veto rule (plan)
For each lidar beam i with range r:
- r below 0.2 m -> drop (self-hit, as before).
- Camera can't judge this beam -> keep. Two cases: beam outside the camera's 60° (|θ| <= 150° in the laser frame), or r under 1.0 m (camera blind).
- Depth scan sees something tall near r -> keep.
- Otherwise -> drop (ground hit).
- Guard `i < len(depth.ranges)` and skip depth scans older than about 0.3 s.
- `depth.ranges[i] == inf` has two meanings: nothing tall there, or outside the camera's view. Use the beam angle to tell them apart.

## Mistakes and fixes (learning record)

| Attempt | Problem | Fix |
|---|---|---|
| Renamed `self.pub` to `self.pubLaser` but kept calling `self.pub.publish` | Crash on first scan; Nav2 aborted startup | Call `self.pubLaser.publish(msg)` |
| Commented out the publish line | `/scan_filtered` got 0 messages | Publish with the renamed publisher |
| Subscribed to the point cloud topic as `LaserScan` | Wrong message type | Let `pointcloud_to_laserscan` convert it |
| `self.pubStereo` on `/depth_scan` plus the converter node | Two publishers on one topic | Remove `pubStereo`; scan_filter will subscribe instead |
| `target_frame: '/depth_scan'`, then `'LaserScan'` | A topic, then a message type, not a TF frame. Every cloud dropped (`Message Filter dropping message`) | `laser` (from `ros2 topic echo /scan --once --field header.frame_id`) |
| Angles `-30.0`, `30.0`, `0.1` | Degrees instead of radians; camera values instead of lidar values | Lidar's -π, π, 0.002095 |
| `range_min/max = 0.11 ± 0.32·π` | Used the height formula as ranges: gave -0.90 and 1.12 m, hiding everything past 1.1 m | Camera limits 1.0 (or 0.5) and 12.0 |
| `min_height: 0.5` | Above what the camera sees at 1 m (max 0.43) | Pick a value between ground hits (~0) and 0.43 |
| `min_height: 0.43` | Exactly the top of the view at 1 m: zero margin, so the fence at 1 m still shows nothing, and any tilt makes it worse | Pick a value with margin on both sides, about 0.15-0.2 |
| `range_min: -0.9`, `range_max: 1.12` left in | Still hides everything past 1.12 m | 1.0 (or 0.5) and 12.0 |
| `self.depth.header.stamp - msg.header.stamp < 0.3` | A stamp is a `builtin_interfaces/Time` message, not a number, so `-` raises `TypeError`. The order is also backwards: depth minus lidar is usually negative, so it would always look fresh | Convert each stamp to seconds (or `rclpy.time.Time.from_msg`), then lidar minus depth |
| `on_depthscan` also called `self.pubLaser.publish(msg)` | Camera scans were sent to `/scan_filtered` as if they were lidar scans, so SLAM would get a front-only scan mixed in | `on_depthscan` only stores the message |

### Two sensors at different rates: the "latest value" pattern
- The depth callback only **stores** the newest camera scan (`self.depth = msg`). It does no math and publishes nothing.
- The lidar callback does **all** the work: it reads whatever `self.depth` holds, vetoes beams, and publishes once.
  The lidar drives the output because SLAM needs exactly one filtered scan per lidar scan.
- The freshness check (stamp difference under 0.3 s) covers the case where the camera falls behind.
- rclpy's default executor runs one callback at a time, so the two callbacks never run at once and no lock is needed.
- The publisher is only the "send" at the end. The math goes in the callback before it.

### Reading a scan at an angle, and how the camera's cone becomes a scan
- A `LaserScan` is a list. Beam `i` points at `angle = angle_min + i * angle_increment`.
  Going the other way: `i = round((angle - angle_min) / angle_increment)`.
- With angle_min = -π and increment 0.002095: i = 0 and i = 2999 point at the robot's front (±π), i ≈ 1500 points backward (0).
- The camera produces a 3D cone of points (about 770,000 per frame). `pointcloud_to_laserscan` flattens it before our code sees it:
  1. Moves every point into the `laser` frame.
  2. Throws away points outside `min_height`..`max_height` (this removes the ground).
  3. Works out each remaining point's direction (angle) and flat distance, and puts it in the matching angle slice.
  4. Keeps only the **nearest** point in each slice.
- Result: `depth.ranges[i]` = distance to the nearest *tall* thing in direction i, or `inf` if there is none (or the camera
  didn't look that way). Same format and same index meaning as the lidar, so the veto just compares `msg.ranges[i]` with `depth.ranges[i]`.
- The camera's 60° covers |angle| > 150°: i from 0 to about 250 and from about 2750 to 2999. That's about 500 beams,
  which matches the 511 finite beams measured in the test.

### Checking how old the depth scan is
- Every message carries `header.stamp`: the time the sensor took the reading, as `sec` (whole seconds) and `nanosec` (billionths).
  In seconds: `stamp.sec + stamp.nanosec * 1e-9`.
- Age of the depth scan = lidar stamp - depth stamp. Example: lidar 105.30 s, depth 105.10 s -> 0.20 s old -> fresh.
- Compare the two stamps, not `time.time()`. With `use_sim_time`, stamps are **simulation** time, and the sim on this Mac
  runs slower than real time, so wall-clock time would make every depth scan look too old.
- No extra variable is needed: `self.depth` already holds the depth scan, stamp included.

## Step 2 template (veto in `scan_filter`)
New constants: `CAM_MIN_RANGE = 1.0`, `CAM_HALF_FOV` (half of 60°), `MATCH_TOL` (how close depth and lidar ranges must be),
`MAX_DEPTH_AGE = 0.3` s. New pieces: `self.depth = None`, a `/depth_scan` subscription with `qos_profile_sensor_data`,
`on_depth` to store the latest message, `camera_sees(angle)` using the fact that the robot's front is at ±π in the laser frame,
and a freshness check comparing the two header stamps. Then the loop from the veto rule above.

### Step 2 in plain terms: four example beams
Both scans are lists of 3000 distances, one per direction, and index i is the same direction in both.
In the laser frame, i = 0 and i = 2999 point at the robot's front (±π), and i = 1500 points backward (0).
The depth list only has real numbers in the front 60°; everything else is `inf`.

| Beam | Lidar r | Depth d | Decision | Why |
|---|---|---|---|---|
| Straight ahead, fence | 3.44 m | 3.44 m | Keep | Camera sees something tall at the same distance |
| Straight ahead, rising ground | 1.07 m | inf (or the fence, 3.4 m) | Drop | Lidar hit something, camera sees nothing tall there: ground |
| Sideways (90°) | 2.0 m | inf | Keep | Outside the camera's view, so `inf` means "didn't look", not "nothing there" |
| Ahead, very close | 0.7 m | inf | Keep | Camera is blind under 1.0 m |

## Side note: Zenoh warnings
Every ROS command prints two `zenoh_config` warnings about deprecated settings (`peers_failover_brokering`, `peer.mode`, `peer.linkstate`).
They come from the config file shipped with `rmw_zenoh`, not our project, and are harmless.

## AI help / my work
- **AI help:** explained the slam_toolbox limit and veto idea, gave the step plan and node template with blanks,
  measured frames, angles and point cloud heights in a headless sim, derived the camera view formula, reviewed my edits.
- **My work:** step 0 fixes and step 1 parameter choices in `scan_filter.py` and `lawn.launch.py` (in progress).
