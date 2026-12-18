# Lecture notes: what changed on 2026-12-18, how it works, how you'd do it

Video version: [video/lecture.mp4](video/lecture.mp4) (about 4 minutes, with voiceover).

Six short lectures. Each one says **what changed** (file and line), **how it works**, **how you'd do it yourself**, and ends with questions to check you understood.

Files touched:

| File | Change |
|---|---|
| `src/roomba_sensors/roomba_sensors/scan_filter.py` | depth veto |
| `src/roomba_sensors/launch/lawn.launch.py` | veto switch, coverage nodes (your `depth_to_scan` node was already there) |
| `src/roomba_sensors/config/nav2_params.yaml` | odometry topic, camera in the costmaps, slower turning |
| `src/roomba_sensors/config/my_slam.yaml` | match scans more often, search wider |
| `src/roomba_sensors/config/lawn.rviz` | 4 new displays |
| `src/roomba_coverage/` (new package) | `coverage_tracker.py`, `coverage_planner.py` |

---

## Lecture 0: the big picture

The robot has to do three jobs, over and over:

1. **Sense:** lidar (`/scan`), depth camera (`/oak/stereo/depth/points`), wheels + IMU (`ekf_node`).
2. **Know where it is and what's blocked:** slam_toolbox builds `/map` and the `map→odom` transform. Nav2's costmaps mark what's dangerous.
3. **Decide and drive:** our planner picks a spot, and Nav2 plans a path and publishes `/cmd_vel`.

Before today, step 1 had dirty data (phantom walls), and step 3 had no "decide" part. Today's work cleans step 1, fixes step 2, and adds step 3.

```
/scan ─────────► scan_filter ──► /scan_filtered ──► slam_toolbox ──► /map ──► coverage_tracker ──► /coverage/grid
camera ─► depth_to_scan ─► /depth_scan ─┘   └──────► Nav2 costmaps ◄─┘                                │
                                                          │                                           ▼
                                                          └──────────────► coverage_planner ──goal──► Nav2 ──► /cmd_vel
```

See [diagrams/mowing_pipeline.svg](diagrams/mowing_pipeline.svg).

---

## Lecture 1: the depth veto (`scan_filter.py`)

### The problem
The lidar sees one flat slice about 0.26 m above the grass. Where the lawn rises, that slice runs into the grass about 1.9 m ahead. SLAM can't tell grass from a wall, so it draws a wall. These are the "phantom walls".

### The idea
The camera sits higher and sees over the bump. Your step 1 node, `depth_to_scan`, keeps only camera points 0.18–1.0 m above the lidar, and flattens them into a scan with **the lidar's exact angles**. So:

- `msg.ranges[i]` = lidar: nearest thing of **any** height in direction i
- `self.depth.ranges[i]` = camera: nearest **tall** thing in direction i

If the lidar sees something at 1.9 m but the camera sees nothing tall until 4.2 m, the lidar hit was grass.

### The code (lines 46–69)
```python
for i, r in enumerate(msg.ranges):
    if r < MIN_RANGE:                       # 1. robot's own body
        out.append(math.inf); continue
    angle = msg.angle_min + i * msg.angle_increment
    if not fresh or not math.isfinite(r) or r < CAM_MIN_RANGE or not camera_sees(angle):
        out.append(r); continue             # 2. camera can't judge: keep
    d = min(self.depth.ranges[(i + k) % n] for k in range(-WINDOW, WINDOW + 1))
    if d <= r + MATCH_TOL:
        out.append(r)                       # 3. camera agrees: keep
    else:
        out.append(math.inf)                # 4. nothing tall there: drop
```

Each piece, and why:

| Piece | Why |
|---|---|
| `camera_sees(angle)`: `abs(angle) > pi - 28°` | The laser frame is turned 180°, so the front is at ±π. The camera is 60° wide; 28° leaves a margin at the edges. |
| `r < CAM_MIN_RANGE` → keep | The camera can't measure under 1 m, so it has no opinion there. |
| `fresh` | `abs(lidar_time - depth_time) < 0.3 s`. If the depth scan is old, the robot may have turned since, so it would be looking the wrong way. |
| `WINDOW = 4` and `% n` | Lidar and camera aren't in the same spot, so an edge can land a beam or two over. `% n` wraps because straight ahead is split between i=0 and i=2999. |
| `MATCH_TOL = 0.3` | A real wall is seen at about the same distance by both. 0.3 m of slack covers the sensors being in different places. |

**Key rule:** when unsure, **keep**. Dropping a real wall is worse than keeping a phantom.

### Bugs fixed from your version
- `self.compare_timestamps(self, msg, self.depth)` passed `self` twice, so it would crash. The fix is `self.compare_timestamps(msg, self.depth)`.
- The window didn't wrap at i = 0 / 2999.

### How you'd do it yourself
1. Print both scans side by side for the camera's beams:
   ```bash
   ros2 topic echo /depth_scan --once --field ranges
   ```
   Check that i = 0–250 and 2750–2999 have numbers and the middle is `inf`.
2. Write the rule as plain-English cases first (the table above), then turn each case into an `if`.
3. Add a counter (`dropped`) and log it. You can't tell a filter works if it's silent.
4. Turn it off and on (`depth_veto:=False`) and compare `/scan` and `/scan_filtered` in RViz.

### Check yourself
1. Why can't we just put `/depth_scan` straight into slam_toolbox?
2. What happens to a 0.35 m tall box 2 m ahead? (Hint: the lidar is about 0.26 m up; where does the camera's band start?)
3. Why `abs()` in the time check, and not `lidar - depth`?

---

## Lecture 2: Nav2 fixes (`nav2_params.yaml`)

### Change 1: odometry topic (lines 45, 70, 394)
`odom_topic` was `/odom` or `odom`, but **nothing publishes `/odom`**. The EKF publishes `/odometry/filtered`. Nav2 reads the robot's current speed from this topic. With nothing on it, the controller thought the robot was always standing still.

**How you'd find this:**
```bash
ros2 topic info /odom          # Publisher count: 0
ros2 topic list | grep odom    # /odometry/filtered, /odometry/wheels
```
Then grep the params file for `odom_topic` and fix every one.

### Change 2: camera in the costmaps (lines 216–233, 257–274)
Each costmap layer reads a list of `observation_sources`. We went from `scan` to `scan depth` and described `depth`:

```yaml
depth:
  topic: /depth_scan
  data_type: "LaserScan"
  inf_is_valid: False
  raytrace_min_range: 1.0
  obstacle_min_range: 1.0
```

- **Why `/depth_scan` and not the 770,000-point cloud?** The cloud costs a lot of CPU, and its height filter works in the map frame, which is wrong on a slope. `/depth_scan` is already height-filtered relative to the robot.
- **Why `inf_is_valid: False`?** In `/depth_scan`, `inf` means "camera wasn't looking that way". If the costmap read `inf` as "the ray went far and hit nothing", it would wipe out every obstacle in the 300° the camera can't see.
- **Why min range 1.0?** The camera can't see closer than that.

**How to check it worked:** look in the log for `Subscribed to Topics: scan depth`.

### Change 3: slower turning (lines 115, 390–391)
MPPI `wz_max` went from 1.9 to 1.0 rad/s, and the velocity smoother from ±2.0 to ±1.0. Fast spins made the SLAM heading jump (Lecture 5). The smoother limit must match the controller's, or one of them caps the other.

### Check yourself
1. If you set `inf_is_valid: True`, what would you see in RViz's local costmap behind the robot?
2. Why do the controller and the velocity smoother both need the turn limit?

---

## Lecture 3: the coverage tracker (`coverage_tracker.py`)

### Job
Remember which parts of the lawn have been mowed.

### How
**1. Split the world into 0.25 m squares.** A square's id is
```python
ix = floor(x / 0.25)
iy = floor(y / 0.25)
```
That id never changes, even when SLAM makes the map bigger. The mowed squares are just a Python `set` of `(ix, iy)`.

**2. Ten times a second, mark under the mower** (`mark_mowed`, line 42).
- Ask TF where `base_link` is in `map`:
  ```python
  t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
  ```
  `Time()` means "the latest you have".
- Mark every square whose centre is within `mow_radius` (0.2 m).

**3. Once a second, publish a grid** (`classify` and `publish_grid`, lines 56–115).
- The SLAM map is 5 cm per pixel, so each square holds 5×5 = 25 pixels.
- A square is:
  - **blocked (100)** if any pixel is a wall,
  - **grass (0)** if at least half are free,
  - otherwise **unknown (−1)**.
- Then every square in the mowed set becomes **mowed (50)**.
- It publishes `/coverage/grid` (an OccupancyGrid, so RViz can show it) and `/coverage/percent`.

`np.add.at(total, (rows, cols), 1)` counts pixels per square without a Python loop. `rows` and `cols` say which square each pixel belongs to.

**QoS detail:** slam_toolbox publishes `/map` as *transient local*, meaning a new subscriber gets the last map straight away. Our subscriber must ask for the same, or it gets nothing until the next update.

### How you'd do it yourself
1. Start with only `mark_mowed` and print the set's size. Drive around with RViz goals and watch it grow.
2. Add the grid publish, and show it in RViz as a Map display (color scheme "costmap").
3. Only then add the map classification.

### Check yourself
1. Why use global ids `(ix, iy)` instead of row/column in the published grid?
2. Why is `mow_radius` (0.2) smaller than `cell_size` (0.25)?

---

## Lecture 4: the coverage planner (`coverage_planner.py`)

### Job
Decide where to go next, and tell Nav2. This is the "path algorithm node", and it's also how Nav2 gets "connected to the movement". Nav2 already drives the wheels; it just needed goals.

### The loop (`tick`, line 138, runs every second)
```
if Nav2 is busy: check the 60 s timeout, then wait
else:
    find robot square (TF)
    target = nearest_unmowed(robot square)      # BFS
    goal   = stretch(target)                    # make a stripe
    send goal to Nav2
when Nav2 answers: add the goal square to `tried`, become free again
```

### Step 1: BFS (`nearest_unmowed`, line 94)
Breadth-first search starts at the robot's square:

```python
queue = deque([start])
while queue:
    row, col = queue.popleft()
    if self.is_target(row, col):
        return row, col
    for dr, dc in ((0, self.last_dir), (0, -self.last_dir), (1, 0), (-1, 0)):
        nxt = (row + dr, col + dc)
        if nxt not in seen and self.can_drive(*nxt):
            seen.add(nxt); queue.append(nxt)
```

- A queue means it checks everything 1 step away, then 2 steps, and so on. **The first target it finds is the closest one by driving distance.**
- It only spreads through drivable squares (`can_drive`), so it goes around the tree, never through it.
- It checks the current stripe direction first (`last_dir`), so on ties it keeps going the way it was going.

**`is_target`** = grass, not mowed, not in `tried`, and costmap value < `goal_cost` (60). That last part keeps goals from being pressed against the fence, where Nav2 would fail.

### Step 2: stretch (`stretch`, line 109)
From the target, walk along x in both directions while the next square is also a target, up to 3 m. Take the longer side. The far end becomes the goal. That's what turns "go to the nearest square" into **stripes**.

### Step 3: talk to Nav2 (`send`, line 166, and the callbacks)
Nav2 is an **action server**: you send a goal, it accepts or rejects, and later it sends a result.

```python
self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
self.nav.send_goal_async(goal).add_done_callback(self.on_goal_response)
# on_goal_response: if accepted, handle.get_result_async().add_done_callback(self.on_result)
```

Everything is `async` with callbacks, because `rclpy.spin` must keep running to receive TF and maps. A blocking wait would freeze the node.

The goal yaw is `atan2(goal - robot)`, which faces the way the robot will drive, so Nav2 doesn't spin on the spot at the end.

### Why each safety rule exists
| Rule | What went wrong without it |
|---|---|
| `tried` set | Goal tolerance is 0.25 m but the mower only cuts 0.2 m around itself. A square could stay unmowed after a "successful" goal and get picked forever. |
| Rejected goal → retry, not `tried` | In the first test, Nav2 rejected goals during start-up and the planner blacklisted a good spot. |
| 60 s timeout | The robot stuck on a bump forever. |
| BFS passes cost < 99, goals need < 60 | The robot starting next to a wall couldn't search at all. |

### How you'd do it yourself
1. First send **one** hard-coded goal with an ActionClient and print the result status. This proves the Nav2 connection.
2. Write BFS on a small hand-made numpy grid in plain Python (no ROS), and print the result.
3. Plug in the real grid. Publish your goal on `/coverage/next_goal` so you can see it in RViz.
4. Add the stretch, then the safety rules one at a time as you hit each problem.

[animations/coverage.html](animations/coverage.html) runs these exact rules, step by step.

### Check yourself
1. Why BFS and not "closest square by straight-line distance"?
2. What would happen without the `tried` set? Trace it with the 0.25 vs 0.2 numbers.
3. Why does the animation end at 71%, not 100%?

---

## Lecture 5: debugging the SLAM drift (`my_slam.yaml`)

This lecture is about **method**: change one thing, measure, repeat.

### Symptom
The map grew copies of the fence, shifted and rotated.

### Step 1: list the suspects, test each with a measurement
| Suspect | Test | Result |
|---|---|---|
| My new veto | same run with `depth_veto:=False` | ghosts either way: not it |
| Robot tilting | read roll/pitch from `/imu/data` | under 3°: not it |
| Heading wrong | compare to Gazebo's true pose | odometry heading within 1°: not it |
| Position wrong | same | odometry 1–4 m off (wheel slip); SLAM usually within 0.3 m but spikes to 0.8 m |

### Step 2: the trap in measuring
The first comparison showed 8–18° heading errors. That turned out to be timing: the true pose and the TF were read at different moments while the robot turned. The fix is to read Gazebo's pose message, take **its timestamp**, and look TF up at that exact time:

```python
self.tf_buffer.lookup_transform('map', 'base_link', gazebo_stamp)
```

Real error turned out to be under 2°. **Always time-match before you compare two sensors.**

### Step 3: find the cause
slam_toolbox only matches a new scan after 0.5 m of driving or 0.5 rad of turning. It searches ±0.25 m around the odometry guess. If the wheels slip more than that between two matches, the right answer is outside the search box, so SLAM keeps a wrong pose and draws that scan shifted: a ghost fence.

### Step 4: the fix (lines 44, 45, 59)
```yaml
minimum_travel_distance: 0.2            # was 0.5
minimum_travel_heading: 0.2             # was 0.5
correlation_search_space_dimension: 0.8 # was 0.5, so +-0.4 m
```
Less slip builds up between matches, and the bigger box catches what does.

### Step 5: measure again
| | Mean | Worst | Over 0.3 m |
|---|---|---|---|
| Before | 0.24 m | 0.82 m | 27 % |
| After | 0.09 m | 0.28 m | 0 % |

That's even though odometry was worse in the second run. See [diagrams/slam_error_before_after.svg](diagrams/slam_error_before_after.svg) and [animations/slam_drift.html](animations/slam_drift.html).

### How you'd do it yourself
1. Get ground truth:
   ```bash
   gz topic -e -n 1 -t /world/lawn_world/pose/info
   ```
   (find the `rosbot` block)
2. Write a small node that, every 2 s, reads that pose and its stamp, looks up `odom→base_link` and `map→base_link` at that stamp, and prints the error.
3. Run it for a few minutes before and after each change. Compare the mean and the worst error, not one sample.

### Check yourself
1. Why did matching more often help even though odometry got worse?
2. What's the cost of matching more often?

---

## Lecture 6: making a new ROS 2 Python package (`roomba_coverage`)

What a minimal `ament_python` package needs:

```
roomba_coverage/
  package.xml              # name + dependencies (rclpy, nav2_msgs, tf2_ros, numpy, ...)
  setup.py                 # entry_points: 'coverage_tracker = roomba_coverage.coverage_tracker:main'
  setup.cfg                # where scripts get installed (lib/roomba_coverage)
  resource/roomba_coverage # empty file; lets ROS find the package
  roomba_coverage/__init__.py
  roomba_coverage/coverage_tracker.py
  roomba_coverage/coverage_planner.py
```

The quick way to make one:
```bash
cd src
ros2 pkg create roomba_coverage --build-type ament_python --dependencies rclpy nav_msgs nav2_msgs tf2_ros std_msgs geometry_msgs
```

Then:
1. Add each node to `entry_points` in `setup.py`.
2. Build it:
   ```bash
   colcon build --symlink-install --packages-select roomba_coverage
   ```
3. In **every new terminal**, run `source install/local_setup.zsh`.
4. Add it to the launch file as a `Node(package='roomba_coverage', executable='coverage_planner', ...)`, with `condition=IfCondition(LaunchConfiguration('coverage'))` so you can switch it off.

Remember from earlier: with `--symlink-install`, Python edits are live, but a **new** file or entry point needs a rebuild.

---

## Answers

<details><summary>Lecture 1</summary>

1. slam_toolbox takes exactly one LaserScan topic.
2. The lidar (about 0.26 m up) hits it, but the camera's band starts 0.18 m above the lidar (about 0.44 m off the ground), so the camera doesn't see it. Beyond 1 m the veto drops that hit; inside 1 m it's kept again. Anything shorter than about 0.26 m is missed by both sensors.
3. The depth scan can be a little newer or older than the lidar scan. Either way, what matters is how far apart they are.
</details>

<details><summary>Lecture 2</summary>

1. Obstacles behind and beside the robot would vanish from the local costmap as soon as they're marked.
2. The controller plans with its limit; the smoother cuts anything above its own. If they differ, the robot doesn't do what the controller planned.
</details>

<details><summary>Lecture 3</summary>

1. The grid's origin moves when the SLAM map grows, so row/column numbers change. Global ids don't.
2. Driving along a row of square centres then marks only that row. The neighbours are 0.25 m away, which is outside 0.2 m.
</details>

<details><summary>Lecture 4</summary>

1. The straight-line nearest square might be behind a wall.
2. Nav2 says "arrived" 0.25 m away, the square isn't cut, the planner picks the same square, Nav2 says "arrived" again without moving, and this repeats forever.
3. Squares next to walls are never goals (`goal_cost`).
</details>

<details><summary>Lecture 5</summary>

1. SLAM only has to fix the slip since the last match. Matching more often means smaller slips, inside the box.
2. More CPU, and more scans in SLAM's graph.
</details>
