# Autonomous Lawn Mower (CSCI 4551)

A Husarion ROSbot XL in Gazebo that mows a fenced lawn. It maps the lawn with SLAM, avoids
obstacles with its LiDAR and depth camera, and cuts the grass as it drives. It can also mow a
picture or text into the lawn.

**Platform:** ROS 2 Jazzy, Gazebo Harmonic, Ubuntu 24.04.

## What is in here

| Package | What it holds |
|---|---|
| `src/roomba_sensors` | Sensor nodes, the main launch file `lawn.launch.py`, SLAM and Nav2 config, older test worlds |
| `src/roomba_motion` | `motion_control`, which drives the mower (roam or pattern) |
| `grass_sim` | The lawn world, the grass model, and the nodes that cut and draw the grass |
| `grass_msgs` | Messages for grass cell updates |

### Nodes started by `lawn.launch.py`

| Node | Package | What it does |
|---|---|---|
| `scan_filter` | roomba_sensors | Drops LiDAR hits on the robot itself, publishes `/scan_filtered` (used by SLAM, Nav2 and `motion_control`) |
| `depth_watch` | roomba_sensors | Finds low obstacles the LiDAR misses with the depth camera, publishes `/low_obstacle_distance` |
| `motion_control` | roomba_motion | Drives the mower. `roam` wanders and avoids obstacles, `pattern` mows a picture |
| `grass_view_node` | grass_sim | Spawns the grass in Gazebo and redraws it as it gets cut |
| `slam_pose_relay` | grass_sim | Publishes where the robot thinks it is (SLAM, `map` to `base_link`) on `/grass/robot_pose` |
| `grass_robot_node` | grass_sim | Finds the grass cells under the robot while the blade is on, publishes `/grass/cell_updates` |
| `blade_switch` | grass_sim | Blade level when not pattern mowing (0 off, 1 high, 2 medium, 3 low) |
| SLAM, Nav2, RViz | slam_toolbox, nav2 | Mapping, navigation, and Nav2's `collision_monitor`, which stops commands before a collision |

Grass is cut where the robot *thinks* it is, so localization error shows up as cuts in the wrong
place. All driving commands go to `/cmd_vel_smoothed` and pass through Nav2's `collision_monitor`
before reaching the wheels.

## Option 1: Ubuntu 24.04 (recommended)

Works on Ubuntu 24.04, or Windows through WSL2 with Ubuntu 24.04.

1. Install ROS 2 Jazzy by following the official guide:
   https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html

2. Install the robot, simulator, mapping and navigation packages:

   ```
   sudo apt update
   sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-rosbot-gazebo \
     ros-jazzy-slam-toolbox ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
     ros-jazzy-teleop-twist-keyboard python3-colcon-common-extensions python3-numpy python3-pil
   ```

3. Clone and build:

   ```
   git clone https://github.com/Maestro-15/csci4551-roomba.git
   cd csci4551-roomba
   source /opt/ros/jazzy/setup.bash
   colcon build --symlink-install
   source install/setup.bash
   ```

   Run `source /opt/ros/jazzy/setup.bash` and `source install/setup.bash` in every new terminal.

## Option 2: Docker (macOS, Windows, any Linux)

Use this if you are not on Ubuntu 24.04. The image is Ubuntu 24.04 with everything above installed,
and builds on Intel and Apple Silicon.

```
git clone https://github.com/Maestro-15/csci4551-roomba.git
cd csci4551-roomba
./enter_vnc.sh
colcon build --symlink-install
source install/setup.bash
```

`./enter_vnc.sh` builds the image the first time (several minutes), then opens a shell in the
container. Run it again for a second shell. Gazebo and RViz windows show up in your browser at
http://localhost:6080/vnc.html?autoconnect=true&resize=scale. Rendering is done on the CPU, so the
sim runs slower than on a native install.

The repo is mounted at `/ws`, so edits on your machine show up inside. The container keeps its own
`build/` and `install/` in Docker volumes, so they don't mix with a build on your machine.

On Linux with an NVIDIA GPU, `./enter.sh` shows the windows on your own display instead and
renders on the GPU. Build the image first with `docker build -t csci4551-roomba:jazzy .`.

## Running it

One command starts everything: Gazebo with the lawn, the robot, SLAM, Nav2, RViz and the grass.

```
ros2 launch roomba_sensors lawn.launch.py
```

Then pick how the mower drives.

### Mow a picture or text

```
ros2 launch roomba_sensors lawn.launch.py drive:=pattern pattern_text:=UMN
ros2 launch roomba_sensors lawn.launch.py drive:=pattern pattern_image:=/path/to/picture.png
```

- The robot drives back and forth in rows like a printer and turns the blade on only over black
  parts of the picture.
- A picture must be black on white. Black gets mowed. Keep lines thick (about 5% of the picture
  width or more), simple shapes work best.
- In Docker, the picture must be inside the repo folder (seen as `/ws/...` in the container).
- `pattern_size:=4.0` sets the longest side in meters (default 6, keep it under 7 to stay inside
  the fence). Smaller is faster.

### Roam and mow

```
ros2 launch roomba_sensors lawn.launch.py drive:=roam
```

`motion_control` drives forward, turns away from obstacles seen by the LiDAR or depth camera, and
backs out when stuck. Grass under the robot is cut.

### Drive it yourself

Start the sim with `ros2 launch roomba_sensors lawn.launch.py`, then in a second terminal:

```
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -r cmd_vel:=cmd_vel_smoothed
```

Keys: `i` forward, `,` back, `j` / `l` turn, `k` stop, `q` / `z` faster or slower. The remap sends
the keys through Nav2's `collision_monitor`, so the robot stops before it hits the fence.

You can also click **2D Goal Pose** in RViz and pick a spot; Nav2 drives there.

### Launch options

| Option | Default | What it does |
|---|---|---|
| `drive` | `none` | `none` (keyboard or Nav2 goals), `roam`, or `pattern` |
| `pattern_text` | `UMN` | Text to mow in pattern mode |
| `pattern_image` | none | Black and white picture to mow (used instead of the text) |
| `pattern_size` | `6.0` | Longest side of the pattern in meters |
| `grass` | `True` | `False` runs the lawn without grass |
| `blade` | `3` | Cut height when not pattern mowing: 1 high, 2 medium, 3 low |
| `gui` / `show_rviz` | `True` | `False` hides the Gazebo or RViz window |
| `slam` / `nav` | `True` | Turn SLAM or Nav2 off |

## Older test worlds

These test the sensors and obstacle avoidance indoors, without grass.

| Launch file | World |
|---|---|
| `obstacle_room.launch.py` | 6 x 6 m room with a few obstacles |
| `complex_room.launch.py` | 10 x 10 m room with 26 mixed obstacles, including low ones the LiDAR cannot see |
| `house.launch.py` | The team's house map. Starts `stop_before_hit` too (`drive:=False` to turn that off) |

In these worlds, drive with `depth_watch` plus `stop_before_hit` (which uses the raw LiDAR):

```
ros2 launch roomba_sensors complex_room.launch.py
ros2 run roomba_sensors depth_watch
ros2 run roomba_sensors stop_before_hit
```

Or use `motion_control` in roam mode. It reads `/scan_filtered` and normally sends commands
through Nav2, which these worlds do not start, so run the filter and point it at `/cmd_vel`:

```
ros2 run roomba_sensors scan_filter
ros2 run roomba_sensors depth_watch
ros2 run roomba_motion motion_control --ros-args -p cmd_topic:=/cmd_vel
```

To see how the nodes connect, run `rqt_graph`. A screenshot is in `docs/rqt_graph.png`.

## Troubleshooting

- **`Package 'roomba_sensors' not found`**: run `source install/setup.bash` in that terminal.
- **Gazebo closes at once with "Unable to find or download file"**, or the build fails with
  "can't copy ... doesn't exist": an old `--symlink-install` build points at files that were
  moved. Delete that package's build and rebuild, for example
  `rm -rf build/grass_sim install/grass_sim && colcon build --symlink-install`.
- **Code changes do nothing**: build with `colcon build --symlink-install`. A plain
  `colcon build` copies the code, so edits need a rebuild.
- **Cuts appear away from the robot, or the map in RViz doubles**: SLAM has lost track. This
  happens when the robot pushes against the fence and its wheels slip. Restart the launch, and
  drive through `cmd_vel_smoothed` as shown above so the collision monitor stops it first.
- **No map in RViz**: check the Fixed Frame is `map` and the Map display uses Transient Local.

## Known limits

- Gazebo's LiDAR sees the grass meshes. Grass taller than about 5 cm shows up as walls and breaks
  SLAM, which is why uncut grass is 5 cm.
- Pushing against a wall makes the wheel odometry count distance the robot never drove, and SLAM
  follows it. The collision monitor prevents this for commands sent through it.
- Pattern detail is limited by the row spacing (0.3 m) and the 0.1 m grass cells.
- The depth camera cannot see an object 7 cm tall once it is closer than about 0.54 m.
- Avoidance has not been tested with moving obstacles.

## AI use

Claude (an AI assistant) generated the launch files, the obstacle and complex room worlds, the
cleaned house world, `sensor_view.py`, `activate_controllers.py`, `enter.sh`, the `Dockerfile` and
this README. Under Lakshya's direction it also wrote the grass visualization (`grass_view_node`),
the SLAM pose relay, `grass_cutting.launch.py`, the pattern mowing mode in `motion_control` with
`pattern.py`, and the lawn launch integration. The roam and stuck logic in `motion_control`,
`lidar_watch`, `stop_before_hit` and `depth_watch` are Lakshya's, written with Claude's
explanations and hints.
