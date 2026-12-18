# 2026-12-18: Finishing the mower (depth veto, coverage nodes, SLAM drift)

Picks up from [Adding the depth camera to SLAM](2026-12-17_depth-camera-into-slam.md).
That entry ended with step 1 done (the `depth_to_scan` node) and step 2 (the veto code) half written.

![Pipeline](diagrams/mowing_pipeline.svg)

## What was left, and where it is now

| Item | Where | Status |
|---|---|---|
| Depth camera into SLAM (veto) | `roomba_sensors/scan_filter.py` | done, tested |
| Connect Nav2 to the movement | (nothing new) Nav2's controller already publishes `/cmd_vel`; the coverage planner sends it goals | done |
| Nav2 reads the right odometry | `nav2_params.yaml`: `odom_topic` → `/odometry/filtered` (3 places) | done |
| Stereo depth in the costmap | `nav2_params.yaml`: second observation source `depth` in both costmaps | done |
| Coverage node (visited / not visited) | new package `roomba_coverage`, `coverage_tracker.py` | done, tested |
| Path algorithm node (next place to go) | `roomba_coverage/coverage_planner.py` | done, tested |
| SLAM map drifting ("ghost" fences) | `my_slam.yaml` + slower turning in `nav2_params.yaml` | fixed, measured |

Everything starts with one command:

```bash
ros2 launch roomba_sensors lawn.launch.py
```

Useful switches: `drive:=none` (drive with RViz goals yourself; `drive:=roam` and `drive:=pattern` run Lakshya's motion_control), `depth_veto:=False` (turn the camera check off to compare).

## Animations

Open these in a browser (double-click the file). Each one has play, pause and step controls.

| File | Shows |
|---|---|
| [animations/veto.html](animations/veto.html) | Top and side view of the depth veto: lidar beams, the camera cone, the keep/drop check beam by beam |
| [animations/coverage.html](animations/coverage.html) | The coverage planner's real rules on a small lawn: BFS rings, the stripe stretch, driving, the `tried` marks |
| [animations/slam_drift.html](animations/slam_drift.html) | Same drive and wheel slip under the old and new SLAM settings, showing where ghost fences come from |

For a written report, take screenshots or a screen recording (Cmd+Shift+5 on a Mac).

---

## 1. The depth veto (step 2 of the depth plan)

The rule (from yesterday), now in code:

```
for every lidar beam i:
    r < 0.2 m                               -> drop (robot's own body)
    depth scan missing/old, or r = inf,
    or r < 1.0 m, or camera can't see i      -> keep (camera can't judge it)
    camera sees something tall within r+0.3  -> keep (real object)
    otherwise                                -> drop (lidar hit the ground)
```

How each piece works:

- **Same index = same direction.** Step 1 made `/depth_scan` use the lidar's exact angles, so `self.depth.ranges[i]` and `msg.ranges[i]` point the same way. The code also checks that both lists have the same length. If they don't, it warns and skips the veto instead of comparing wrong directions.
- **Which beams the camera sees.** `camera_sees(angle)` is `abs(angle) > pi - 28°`. The laser frame is turned 180°, so the front is at ±π. 28° instead of 30° leaves a little margin at the edges of the picture.
- **Fresh enough.** `stamp_to_sec(stamp) = sec + nanosec * 1e-9`. The scans are compared with `abs(lidar - depth) < 0.3 s`. That's your `compare_timestamps`, with one fix: it was called as `self.compare_timestamps(self, msg, ...)`, which passes `self` twice.
- **Look at the neighbours too.** The code takes the nearest depth reading over beams i−4 … i+4 (±0.5°). The two sensors aren't in exactly the same place, so an edge can land one or two beams over. `(i + k) % n` wraps around, because straight ahead is split between i = 0 and i = 2999.
- **Count what we drop.** The node logs `dropped N ground hits`, at most once every 2 s.

**Proof it does the right thing.** A probe printed lidar and depth side by side for the same beams while the robot mowed:

| What happened | lidar `r` | depth `d` | Veto says |
|---|---|---|---|
| Facing the fence | 2.05, 2.15, 2.29 | 2.07, 2.14, 2.24 | keep (agree within ~0.1 m) |
| Facing a rise in the lawn | 1.90, 1.86, 1.88, 1.98 (a smooth arc) | 4.22, 4.57, 4.93, 5.27 (the fence) | drop: the lidar hit grass |

The second row is exactly a phantom wall. The lidar plane clipped the ground about 1.9 m ahead, while the camera looked over the bump and saw the fence 4+ m away.

We also measured how much the robot tilts while driving: pitch −2.8°…+1.1°, roll under 1.5°. So the phantom walls come from **the ground rising ahead**, not from the robot leaning.

---

## 2. Nav2 changes

| Setting | Before | After | Why |
|---|---|---|---|
| `bt_navigator.odom_topic` | `/odom` | `/odometry/filtered` | Nothing publishes `/odom`. The EKF publishes `/odometry/filtered`. |
| `controller_server.odom_topic` | (default `odom`) | `/odometry/filtered` | Same. The controller reads the robot's current speed from here. |
| `velocity_smoother.odom_topic` | `odom` | `/odometry/filtered` | Same (only used in closed-loop mode, but now it's right). |
| costmaps `observation_sources` | `scan` | `scan depth` | Adds the camera ("stereo depth in the costmap"). |
| MPPI `wz_max` | 1.9 rad/s | 1.0 rad/s | Fast spins hurt SLAM (section 5). |
| smoother max/min turn rate | ±2.0 | ±1.0 | Must match the controller. |

The new `depth` source:

```yaml
depth:
  topic: /depth_scan
  data_type: "LaserScan"
  inf_is_valid: False      # inf = camera not looking that way; must NOT clear
  raytrace_min_range: 1.0  # camera can't measure closer than 1 m
  obstacle_min_range: 1.0
  ...
```

Two choices here matter:

- **Why `/depth_scan` and not the raw point cloud?** The raw cloud has about 770,000 points, 10 times a second. The costmap would have to move each one into the map frame and filter it by height. `/depth_scan` is already filtered to "tall things" (0.18–1.0 m above the lidar), and the filtering is done relative to the robot. That's better on a sloped lawn, where height measured in the map frame doesn't mean "tall".
- **Why `inf_is_valid: False`?** `/depth_scan` is `inf` in the 300° the camera can't see. If the costmap read `inf` as "the beam went all the way and hit nothing", it would erase every lidar obstacle behind and beside the robot.

Both costmaps now log `Subscribed to Topics: scan depth`.

---

## 3. `coverage_tracker`: what has been mowed

**Idea:** split the lawn into 0.25 m squares and remember which ones the mower has driven over.

- Ten times a second it asks TF where `base_link` is in `map`. It marks every square whose centre is within `mow_radius` (0.2 m) of the robot.
- Squares have fixed global ids: `ix = floor(x / 0.25)`, `iy = floor(y / 0.25)`. These ids don't change when SLAM grows the map. The mowed set is just a Python `set` of `(ix, iy)`.
- Once a second it turns the 5 cm SLAM map into 0.25 m squares. Each square holds 5×5 = 25 SLAM pixels.
  - **blocked (100)** if any of them is a wall.
  - **grass (0)** if at least half are free.
  - otherwise **unknown (−1)**.
  - Then any square the robot has driven over becomes **mowed (50)**.
- It publishes `/coverage/grid` (an OccupancyGrid, shown in RViz as "Coverage") and `/coverage/percent`.

Numpy does the 5 cm → 25 cm step in one go with `np.add.at`: it counts free and wall pixels per square without a Python loop.

![Coverage grid after a few minutes](diagrams/coverage_grid_example.png)

*White = grass not mowed yet, green = mowed, black = blocked, grey = unknown. This one is from before the SLAM fix, so the walls are smeared.*

---

## 4. `coverage_planner`: where to go next

Every second, if Nav2 isn't busy:

1. **Breadth-first search (BFS) from the robot's square.** Check every square 1 step away, then 2 steps, and so on, moving only through squares the robot can drive on. The first unmowed square it reaches is the **nearest one by driving distance**: the search goes around walls, not through them.
2. **Stretch it into a stripe.** From that square, keep going along x (+x or −x, whichever is longer) while the next square is also unmowed, up to 3 m. The far end is the goal. That turns "nearest square" into **lawn stripes**, back and forth like a real mower.
3. **Send the goal to Nav2** as a `NavigateToPose` action, facing the way the robot will drive. This is the link between our code and the movement: Nav2 plans the path and drives the wheels.
4. **When Nav2 answers** (reached, failed, or more than 60 s), add that square to a `tried` set so it's never picked again. Then go back to step 1.

Small example (R = robot, . = unmowed, # = mowed, X = wall):

```
row 2   .  .  .  .  .
row 1   #  #  #  #  .        BFS from R reaches row 1, col 4 first (2 steps).
row 0   #  R  #  X  .        Stretch along x from (1,4): next square (1,5) is off the lawn → stripe length 0.
```

If that row were all unmowed, the stretch would run along it and the goal would be the far end.

Rules that stop it getting stuck:

| Rule | Problem it prevents |
|---|---|
| Goals only where costmap < `goal_cost` (60) | Picking a spot pressed against the fence that Nav2 can't reach. With our inflation settings, 60 lets the robot's centre come to about 0.42 m from a wall. |
| BFS may pass through squares with cost < 99 | The robot starts next to a wall and can't search at all. |
| `tried` set | The goal checker counts "within 0.25 m" as arrived, but the mower only cuts within 0.2 m. A square can stay unmowed after a "successful" goal, so the robot would pick it again forever. |
| Rejected goal → retry, not `tried` | Nav2 rejects goals for a few seconds at start-up. The first test run blacklisted a good spot this way. |
| 60 s timeout → cancel | The robot stuck on a bump forever. |

---

## 5. The real problem: the SLAM map drifted

Once everything was connected, the robot mowed, but the SLAM map grew **copies of the fence**, shifted and rotated by about 10°:

![Map before the fix: ghost fences](diagrams/map_before_slam_tuning.png)

Here's how we found the cause, one measurement at a time:

| Question | How we checked | Answer |
|---|---|---|
| Is the veto causing it? | Same run with `depth_veto:=False` | No. Ghost fences either way. |
| Is the robot tilting? | IMU roll/pitch while mowing | Barely (< 3°). |
| Is the heading wrong? | Compared Gazebo's true pose with TF at the **same sim timestamp** | Odometry heading within 1° (the IMU is good). |
| Is the position wrong? | Same probe | Odometry is off by 1–4 m after 2 min (mecanum wheels slip on grass). SLAM was usually within 0.3 m, but sometimes 0.6–0.8 m off. |

So **SLAM mostly fixes the wheel slip, but sometimes it doesn't**. The scans it adds during those moments draw the ghost fences.

Why it sometimes fails: slam_toolbox only matches a new scan after **0.5 m of driving or 0.5 rad of turning**, and only searches **±0.25 m** around the odometry guess. If the wheels slip more than 0.25 m between two matches, the right answer is outside the search area. SLAM then trusts the bad odometry.

The fix, in `my_slam.yaml`, is to match more often and search a bit wider:

| Setting | Before | After |
|---|---|---|
| `minimum_travel_distance` | 0.5 m | 0.2 m |
| `minimum_travel_heading` | 0.5 rad | 0.2 rad |
| `correlation_search_space_dimension` | 0.5 (±0.25 m) | 0.8 (±0.4 m) |

Measured every 2 s over about 2.5 minutes of mowing (68 samples before, 70 after):

| | Mean SLAM error | Worst SLAM error | Samples over 0.3 m | Mean odometry error |
|---|---|---|---|---|
| Before | 0.24 m | 0.82 m | 27 % | 1.69 m |
| After | **0.09 m** | **0.28 m** | **0 %** | 3.10 m |

SLAM got better even though odometry was **worse** in the second run.

![Map after the fix](diagrams/map_after_slam_tuning.png)

*One clean fence and almost no phantom walls (one small arc).*

![SLAM error over time, before and after](diagrams/slam_error_before_after.svg)

Raw timelines: [data/drift_timeline.txt](data/drift_timeline.txt) (before) and [data/drift_timeline_tuned.txt](data/drift_timeline_tuned.txt) (after). The chart comes from `python3 data/make_slam_chart.py`.

**A trick worth remembering:** to compare a robot's estimate against simulator truth, look TF up **at the timestamp in the Gazebo message**, not "now". The robot turns up to 1 rad/s, so a 0.1 s mismatch is a fake 6° error. Our first comparison showed 8–18° "errors" that were only timing.

---

## 6. Tuning knobs

| Knob | File | Effect |
|---|---|---|
| `cell_size`, `mow_radius` | launch file (tracker) | Square size and cutting width. Keep `mow_radius` < `cell_size` so one stripe marks one row. |
| `goal_cost` | launch file (planner) | Lower = keep further from walls; higher = mow closer to the fence. |
| `max_run` | launch file (planner) | Longest stripe per goal. Longer = fewer stops. |
| `MATCH_TOL`, `WINDOW`, `MAX_DEPTH_AGE` | `scan_filter.py` | How strict the veto is. |
| `wz_max` | `nav2_params.yaml` (MPPI) | Turn speed: faster mowing vs a steadier SLAM map. |

## 7. Known limits (for the writeup)

- **Slow.** The robot averages 0.12 m/s. It turns in place about 25 % of the time and drives faster than 0.2 m/s only about 17 % of the time. In 4-minute runs it mowed 8–13 %, so the whole lawn would take roughly 30–45 minutes of sim time. The sim itself runs at real-time factor 0.97, so this is the controller's behaviour, not the computer.
- **Never reaches 100 %.** Squares close to the fence (costmap ≥ `goal_cost`) are never targets.
- **Veto only covers the front 56°.** Ground hits to the sides and back still get through. The SLAM fix keeps them from building up much.
- **Veto can hide short real obstacles.** Something lower than 0.18 m above the lidar, more than 1 m ahead, gets dropped. The camera band starts above it. Once the robot is within 1 m the veto stops (the camera can't judge it), so the lidar sees it again. That's fine for a fenced lawn, but not for rocks.
- **One run per setting.** The A/B comparisons are single runs, and runs vary (one veto-off run happened to mow more). Treat the SLAM table as strong evidence and the veto comparison as weak.
- **Not done:** the blade/grass-cutting topics on the teammates' branches aren't merged. The planner doesn't switch a blade on or off.

## 8. Mistakes and fixes this session

| Mistake | Symptom | Fix |
|---|---|---|
| `self.compare_timestamps(self, msg, ...)` | Would raise TypeError (3 arguments for 2) | Call it without the extra `self` |
| Depth window used `max(0, i-4)…min(n, i+5)` | Straight ahead (i ≈ 0 / 2999) only checked one side | `(i + k) % n` wraps around |
| Planner blacklisted goals Nav2 rejected at start-up | First good stripe skipped | Rejection → retry; only finished goals go in `tried` |
| Goal yaw = stripe direction | Extra spin at the end of some goals | Yaw = direction of travel |
| Test sim left running after "stopping" it | Nodes kept running with no parent | Start the launch in its own process group and stop the whole group |
| Compared truth vs TF "now" | Fake 8–18° heading errors | Look TF up at the Gazebo message's timestamp |
| Probe used time 0 when a Gazebo message had no stamp | 2 rows not time-matched (TF time 0 means "latest") | Dropped those rows. The numbers didn't change |

## 9. Check yourself

<details><summary>Why does the veto <em>keep</em> a lidar hit when the depth scan is old?</summary>

If the camera's data is old, it might be looking somewhere else (the robot turned). Dropping a beam can delete a real wall, while keeping one only risks a phantom. So when unsure, keep.
</details>

<details><summary>Why BFS and not "closest square by straight-line distance"?</summary>

The straight-line closest square might be on the other side of a wall. BFS only spreads through drivable squares, so the first one it finds is the closest one you can actually drive to.
</details>

<details><summary>Why did matching scans more often fix SLAM, when odometry got worse?</summary>

SLAM only has to fix the slip that happens between two matches. Matching every 0.2 m instead of every 0.5 m means less slip builds up each time, so the right answer stays inside the ±0.4 m search area.
</details>

<details><summary>Why must <code>inf_is_valid</code> be False for the depth source?</summary>

`inf` in `/depth_scan` means "the camera wasn't looking this way", not "nothing there". If the costmap treated it as a clear ray, it would erase obstacles the lidar saw everywhere the camera can't see.
</details>

## AI help / My work

**AI help (Claude):**
- Finished the step 2 veto code from my half-written version, and fixed the call bug and the wrap-around.
- Fixed the Nav2 odometry topics and added the depth costmap source.
- Wrote the `roomba_coverage` package (tracker and planner).
- Ran headless test runs.
- Wrote measurement probes (veto, tilt, time-matched pose error) and found the SLAM drift cause.
- Tuned slam_toolbox and the turn speed.
- Wrote this entry, the pipeline diagram, the SLAM error chart and the three animations.
- Cut the long comments and docstrings from the new code so it matches the rest of the repo.

**My work:**
- Step 1 `depth_to_scan` settings (target frame, matching angles, height band 0.18–1.0, range 1–12).
- The scan_filter structure and the timestamp helper.
- The task list and the lawn design.
- Reviewing and testing this in RViz.
