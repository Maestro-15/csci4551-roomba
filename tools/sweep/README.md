# Coverage sweep: accuracy and time-to-cut results

`run_sweep.py` runs the mower headless (no Gazebo window, no RViz) many times, changing one setting at a time, and records how much of the lawn each run mowed. It is meant to run unattended on a lab machine.

Each run uses the normal `lawn.launch.py` setup, with one change listed in `sweep.yaml`. A run stops after `sim_minutes` of simulated time, the "max sim time". Its accuracy is the percentage of the lawn mowed by then, as published on `/coverage/percent`.

## One-time setup on the lab machine

[`tools/lab/README.md`](../lab/README.md) has step-by-step instructions that use setup scripts. The commands below are the manual version.

You need ROS 2 Jazzy, Gazebo Harmonic, and the same Husarion packages used on the Mac (`rosbot_gazebo` and the rest). Then build this workspace:

```bash
cd ~/csci4551-roomba            # wherever the repo is checked out
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Check that a single headless run starts before starting a long sweep:

```bash
ros2 launch roomba_sensors lawn.launch.py gui:=False show_rviz:=False
```

Look for `Managed nodes are active` in the output, then press Ctrl-C.

Gazebo still renders the depth camera in headless mode. On a machine with no GPU or display, if the camera topics never appear, try `export LIBGL_ALWAYS_SOFTWARE=1` before running.

## Start the sweep

Run it inside `tmux`, so it keeps going after you log out:

```bash
tmux new -s sweep
source /opt/ros/jazzy/setup.bash && source install/setup.bash
python3 tools/sweep/run_sweep.py run --out sweep_results
```

Leave the session with `Ctrl-b` then `d`, and come back later with `tmux attach -t sweep`.

Without tmux, use `nohup` instead:

```bash
nohup python3 tools/sweep/run_sweep.py run --out sweep_results > sweep.log 2>&1 &
```

The default `sweep.yaml` has 9 settings × 2 repeats = 18 runs of 20 sim-minutes. With 2 in parallel, that is about 3 hours at real-time speed (about 10 hours on CSELabs, where each sim runs at about 0.3× real time). To see the full list first:

```bash
python3 tools/sweep/run_sweep.py list
```

Use `--parallel 3` or more on a machine with spare cores. Each sim uses about 1.5 cores and 1.5 GB of RAM.

## Check on it

```bash
python3 tools/sweep/run_sweep.py status --out sweep_results
```

This prints each finished run's status and % mowed, plus how far along the running ones are.

If the sweep stops (logout, crash, reboot), run the same `run` command again. Runs that already finished are skipped.

## Make the graphs

The plotting script works on a finished or half-finished sweep:

```bash
python3 tools/sweep/plot_sweep.py sweep_results
```

It writes these into `sweep_results/`:

| File | What it shows |
|---|---|
| `accuracy_vs_params.png/.pdf` | % mowed at the max sim time for each setting. One panel per parameter; the default is orange. Bars are the mean, error bars the std, dots the individual runs |
| `time_to_cut.png/.pdf` | % mowed against sim time for the default runs |
| `robot_motion.png/.pdf` | robot path coloured by time, and speed over time |
| `summary.md` | table of mean ± std % mowed, time to reach 25% and 50%, and real-time factor |

## What's in `sweep_results/`

```
sweep_results/
  sweep.yaml            copy of the config that was run
  results.csv           one line per finished run
  runs/<run name>/
    config.json         exact planner settings and launch arguments
    timeline.csv        every sim second: t, % mowed, x, y, yaw, speed
    result.json         final %, time to 10/25/50/75/90 %, distance, real-time factor
    launch.log, planner.log, recorder.log
    nav2_params.yaml / my_slam.yaml   only for runs that change them
```

## Changing what is tested

Edit `sweep.yaml`. Each entry under `sweeps:` names one parameter, its default, the values to try, and where it goes:
- `planner:` parameters of `coverage_planner`
- `launch:` arguments of `lawn.launch.py`
- `nav2:` keys in `nav2_params.yaml`
- `slam:` keys in `my_slam.yaml`

Keys are dotted paths, and `{v}` is replaced by each value. For example:

```yaml
  max_turn_speed:
    default: 1.0
    values: [0.5, 1.9]
    nav2:
      controller_server.ros__parameters.FollowPath.wz_max: '{v}'
```

Write float parameters with a decimal point (`1.0`, not `1`). ROS rejects an integer for a parameter declared as a float.

## How it keeps runs apart

Each parallel slot gets its own `ROS_DOMAIN_ID` (starting at `domain_id_base`, 60) and its own `GZ_PARTITION`. Discovery is limited to the local machine, so runs don't see each other or other people's ROS on the network.

If a classmate is running ROS on the same machine, change `domain_id_base` so your IDs don't overlap.
