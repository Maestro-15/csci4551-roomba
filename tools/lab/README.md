# Running the sweep on a CSELabs machine

Tested on `csel-w106-21.cselabs.umn.edu`: Ubuntu 24.04, 16 cores, 31 GB RAM. ROS 2 Jazzy and Gazebo are installed in `/opt/ros/jazzy`, and your `.bashrc` already sources them.

## What this machine is missing, and how the scripts handle it

| Problem | What the scripts do |
|---|---|
| No apt package for `pointcloud_to_laserscan` or the Husarion ROSbot XL packages, and no sudo | `setup_lab.sh` clones them at the versions on the Mac (`deps.repos`) into `~/mower_deps_ws` and builds them (about 1 minute) |
| Over SSH you can't use the GPU (`/dev/dri/renderD128: Permission denied`), so `--headless-rendering` fails and the lidar and cameras never publish | `env.sh` sources `virtual_display.sh`. That starts a private ThinLinc `Xvnc` display (no network port, a socket only you can open) and sets `LIBGL_ALWAYS_SOFTWARE=1`, so Mesa renders on the CPU with OpenGL 4.5. `lawn.launch.py` sees `MOWER_RENDER_ON_DISPLAY=1` and runs the Gazebo server without `--headless-rendering` |
| Each user is capped at 2500 processes and threads (`ulimit -u`). One sim uses about 600 threads | `LP_NUM_THREADS=2` keeps CPU rendering small. Run at most 3 sims at once in total |
| `lawn.launch.py` passed lowercase `true` for `gz_headless_mode`, which rosbot_gazebo rejects on Linux | Fixed in the launch file |

## Steps

### 1. Copy the code over from your Mac

```bash
rsync -az --exclude build --exclude install --exclude log --exclude 'sweep_results*' --exclude docs/devlog/video \
  ~/Documents/SyncDocs/Class/CSCI4551/FinalProject/ whit3491@csel-w106-21.cselabs.umn.edu:csci4551-roomba/
```

### 2. One-time setup on the lab machine

```bash
ssh whit3491@csel-w106-21.cselabs.umn.edu
cd ~/csci4551-roomba && bash tools/lab/setup_lab.sh
```

### 3. Check one run works (about 2 minutes)

```bash
bash tools/lab/smoke_test.sh
```

It should print `PASS: the planner is sending goals`.

### 4. Start the sweep and the long run, then log out

```bash
bash tools/lab/start_sweep.sh --config tools/sweep/sweep.yaml
SWEEP_SESSION=mower_long SWEEP_OUT=sweep_results_long bash tools/lab/start_sweep.sh --config tools/sweep/long_run.yaml
```

- `sweep.yaml`: 9 settings × 2 repeats × 20 sim-minutes, 2 at a time. That is 18 runs and about 10 hours, because with CPU rendering and 3 sims sharing the machine each runs at about 0.3× real time.
- `long_run.yaml`: one 90 sim-minute run of the default setup, for the time-to-cut curve. About 5 hours.

Both run in `tmux`, so you can close SSH.

### 5. Check on them

```bash
cd ~/csci4551-roomba && source tools/lab/env.sh
python3 tools/sweep/run_sweep.py status --out sweep_results
python3 tools/sweep/run_sweep.py status --out sweep_results_long
tmux ls                          # mower_sweep and mower_long should be listed
tmux attach -t mower_sweep       # live log; leave with Ctrl-b then d
```

If you get logged out or the machine reboots, run the same `start_sweep.sh` commands again. Finished runs are skipped.

### 6. Get the results and plot them, on your Mac

```bash
rsync -az whit3491@csel-w106-21.cselabs.umn.edu:'csci4551-roomba/sweep_results*' ~/Documents/SyncDocs/Class/CSCI4551/FinalProject/
cd ~/Documents/SyncDocs/Class/CSCI4551/FinalProject
~/ros2_jazzy/.pixi/envs/default/bin/python3 tools/sweep/plot_sweep.py sweep_results
~/ros2_jazzy/.pixi/envs/default/bin/python3 tools/sweep/plot_sweep.py sweep_results_long
```

`sweep_results/` gets `accuracy_vs_params`, `time_to_cut` (20 min), `robot_motion` and `summary.md`. `sweep_results_long/` gets the 90-minute `time_to_cut` curve.

## Other notes

- Sharing the machine: other students may be using the same machine at the console. Three sims use nearly all 16 cores. If someone needs the machine, stop with `tmux kill-session -t mower_sweep`, and restart later (finished runs are kept).
- Other machines: `setup_lab.sh pixi` installs ROS 2 itself into your home folder, for machines that have no ROS at all. It isn't needed on CSELabs.

## Files

| File | What it does |
|---|---|
| `setup_lab.sh` | One-time clone and build |
| `env.sh` | `source` it to set up a shell. Starts the virtual display if needed |
| `virtual_display.sh` | Private Xvnc display plus CPU rendering settings |
| `smoke_test.sh` | One headless run: pass or fail |
| `start_sweep.sh` | Starts `tools/sweep/run_sweep.py` in tmux (`SWEEP_SESSION`, `SWEEP_OUT` pick the name and output folder) |
| `deps.repos` | Pinned versions of the source-built packages |
| `pixi.toml` | Fallback ROS 2 install for machines without ROS |
