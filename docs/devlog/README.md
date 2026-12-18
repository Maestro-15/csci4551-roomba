# Dev log: robot lawnmower (CSCI 4551 final project)

Running notes on what was built, why, what broke, and how it was fixed.
Use these entries as source material for the final writeup and the AI disclosure.

## Entries

| Date | Entry | Topics |
|---|---|---|
| Before 2026-12-17 | [Earlier work](earlier-work.md) | Mac setup, lawn world, TF chain, EKF, Nav2 setup fixes, lidar self-hits and `scan_filter`, phantom walls, coverage plan |
| 2026-12-17 | [Project status and node graph](2026-12-17_status-and-node-graph.md) | Git state, headless Nav2 test, what each node and package does, gaps |
| 2026-12-17 | [Adding the depth camera to SLAM](2026-12-17_depth-camera-into-slam.md) | Why slam_toolbox takes one scan, depth veto idea, `pointcloud_to_laserscan` settings, camera view geometry, mistakes and fixes |
| 2026-12-18 | [Finishing the mower](2026-12-18_finishing-coverage-and-slam.md) | Depth veto code and proof, Nav2 odom + depth costmap, coverage tracker and planner (BFS + stripes), SLAM drift diagnosis and fix with before/after numbers |
| 2026-12-18 | [Lecture notes](2026-12-18_lecture-notes.md) | What changed, how it works and how to do it yourself, in 6 lectures with check questions |

## Diagrams

| File | Shows |
|---|---|
| [diagrams/node_graph.svg](diagrams/node_graph.svg) | Nodes running in `lawn.launch.py` and how data flows between them |
| [diagrams/camera_view_at_1m.svg](diagrams/camera_view_at_1m.svg) | Side view: what heights the depth camera can see 1 m ahead |
| [diagrams/mowing_pipeline.svg](diagrams/mowing_pipeline.svg) | Full pipeline: sensors → filter → SLAM/costmaps → coverage tracker/planner → Nav2 |
| [diagrams/map_before_slam_tuning.png](diagrams/map_before_slam_tuning.png) | SLAM map with ghost fences (before tuning) |
| [diagrams/map_after_slam_tuning.png](diagrams/map_after_slam_tuning.png) | SLAM map after tuning: one clean fence |
| [diagrams/coverage_grid_example.png](diagrams/coverage_grid_example.png) | `/coverage/grid`: mowed (green), not mowed (white), blocked (black) |
| [diagrams/slam_error_before_after.svg](diagrams/slam_error_before_after.svg) | Measured SLAM error over time, old vs new SLAM settings |

## Animations

| File | Shows |
|---|---|
| [animations/veto.html](animations/veto.html) | Depth veto, top and side view |
| [animations/coverage.html](animations/coverage.html) | Coverage planner: BFS, stripes, driving |
| [animations/slam_drift.html](animations/slam_drift.html) | How wheel slip and SLAM settings make ghost fences |

## Video

[video/lecture.mp4](video/lecture.mp4): about 4 minutes, animated, with voiceover. It covers phantom walls, the depth veto, the Nav2 fixes, the coverage tracker and planner, and the SLAM drift fix.
Two shorter videos:

| Video | Length | Covers |
|---|---|---|
| [video/bfs.mp4](video/bfs.mp4) | about 2.5 min | straight-line vs driving distance, rings, the queue and `seen` set, why first-in-first-out finds the nearest square, the real `nearest_unmowed` code line by line, tie-breaks |
| [video/slam_fix.mp4](video/slam_fix.mp4) | about 3.5 min | odometry vs scan matching, wheel slip, the search box, how often it matched, the two-part fix, the time-matched measurement, results |

`lecture.mp4` is built by `video/make_video.py`. `bfs.mp4` and `slam_fix.mp4` are built by `video/bfs_video.py` and `video/slam_video.py`, which reuse its drawing code. Run the scripts from `docs/devlog`; they need ffmpeg, Pillow and macOS `say`. To change what is said or shown, edit the `BEATS` list in the script.

## Writeup figures

Figures for the report (PDF and 300 dpi PNG) and their captions are kept outside the repo, in a `FinalProject-writeup` folder next to it, so they are not pushed. They use Gazebo and RViz screenshots and data recorded from a 12-minute run.

## AI use (for the disclosure statement)

Claude (Anthropic) was used as a tutor throughout. In each entry, "AI help" lists what Claude explained, checked or measured,
and "My work" lists what I wrote, chose and debugged. Claude also wrote these log entries from our conversation,
and I review and edit them.
