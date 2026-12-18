#!/usr/bin/env python3
# runs the mower headless for every configuration in sweep.yaml and saves the coverage results
#
#   python3 tools/sweep/run_sweep.py run    [--config tools/sweep/sweep.yaml] [--out sweep_results]
#   python3 tools/sweep/run_sweep.py status [--out sweep_results]
#   python3 tools/sweep/run_sweep.py list   [--config tools/sweep/sweep.yaml]
#
# source ROS 2 and this workspace (install/setup.bash) first. Finished runs are skipped, so it is
# safe to stop it and start it again.
import argparse
import re
import copy
import csv
import json
import os
import queue
import signal
import subprocess
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
CSV_FIELDS = ['run', 'sweep', 'value', 'repeat', 'status', 'final_percent', 'sim_seconds', 'wall_seconds',
              'real_time_factor', 'distance_m', 't10', 't25', 't50', 't75', 't90']
lock = threading.Lock()


def log(msg):
    with lock:
        print(time.strftime('%H:%M:%S'), msg, flush=True)


# ---------------------------------------------------------------- building the list of runs
def fill(template, v):
    # "{v}" in the config becomes the sweep value; yaml turns "[0.5, 0.0, 1.0]" back into a list
    return yaml.safe_load(str(template).replace('{v}', str(v)))


def expand(cfg):
    runs = []
    reps = int(cfg.get('repeats', 1))
    for r in range(1, reps + 1):
        runs.append(dict(name=f'default_r{r}', sweep='default', value=None, repeat=r, changes={}))
    for sweep, spec in cfg.get('sweeps', {}).items():
        for v in spec['values']:
            changes = {}
            for where in ('planner', 'launch', 'nav2', 'slam'):
                for key, template in (spec.get(where) or {}).items():
                    changes.setdefault(where, {})[key] = fill(template, v)
            for r in range(1, reps + 1):
                runs.append(dict(name=f'{sweep}={v}_r{r}', sweep=sweep, value=v, repeat=r, changes=changes))
    return runs


def set_dotted(d, dotted, value):
    keys = dotted.split('.')
    for k in keys[:-1]:
        d = d.setdefault(k, {})
    d[keys[-1]] = value


def params_file(src, changes, dst):
    data = yaml.safe_load(open(src))
    data = copy.deepcopy(data)
    for key, value in changes.items():
        set_dotted(data, key, value)
    yaml.safe_dump(data, open(dst, 'w'), sort_keys=False)
    return dst


def share_config(name):
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('roomba_sensors'), 'config', name)


# ---------------------------------------------------------------- one run
def start(cmd, logfile, env):
    return subprocess.Popen(cmd, stdout=open(logfile, 'w'), stderr=subprocess.STDOUT, env=env,
                            start_new_session=True)


def stop(proc, grace=15):
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, signal.SIGINT)
        proc.wait(timeout=grace)
    except (subprocess.TimeoutExpired, ProcessLookupError):
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


def log_has(path, text):
    try:
        return text in open(path, errors='ignore').read()
    except FileNotFoundError:
        return False


def run_once(run, cfg, out, slot):
    d = os.path.join(out, 'runs', run['name'])
    os.makedirs(d, exist_ok=True)
    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = str(int(cfg.get('domain_id_base', 60)) + slot)
    env['GZ_PARTITION'] = f'mower_sweep_{os.getpid()}_{slot}'
    env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    env['PYTHONUNBUFFERED'] = '1'

    planner = dict(cfg.get('planner', {}))
    planner.update(run['changes'].get('planner', {}))
    launch_args = {'gui': 'False', 'show_rviz': 'False'}
    launch_args.update({k: str(v) for k, v in cfg.get('launch', {}).items()})
    launch_args.update({k: str(v) for k, v in run['changes'].get('launch', {}).items()})
    # drive:=coverage is started here (with this run's planner params) instead of by the launch file;
    # roam and pattern are started by the launch file
    drive = launch_args.get('drive', 'coverage')
    if drive == 'coverage':
        launch_args['drive'] = 'none'
    if run['changes'].get('nav2'):
        launch_args['nav_params'] = params_file(share_config('nav2_params.yaml'), run['changes']['nav2'],
                                                os.path.join(d, 'nav2_params.yaml'))
    if run['changes'].get('slam'):
        launch_args['slam_params'] = params_file(share_config('my_slam.yaml'), run['changes']['slam'],
                                                 os.path.join(d, 'my_slam.yaml'))
    json.dump(dict(run=run, planner=planner, launch=launch_args), open(os.path.join(d, 'config.json'), 'w'), indent=1)

    sim_s = float(cfg['sim_minutes']) * 60
    wall_limit = sim_s / float(cfg.get('min_real_time_factor', 0.3)) + 600
    launch_log = os.path.join(d, 'launch.log')
    launch = planner_p = recorder = None
    t_start = time.time()
    status = 'ok'
    result_note = None
    try:
        launch = start(['ros2', 'launch', 'roomba_sensors', 'lawn.launch.py'] + [f'{k}:={v}' for k, v in launch_args.items()],
                       launch_log, env)
        deadline = time.time() + float(cfg.get('startup_timeout_s', 300))
        while not log_has(launch_log, 'Managed nodes are active'):
            if launch.poll() is not None or time.time() > deadline:
                return dict(status='startup_failed')
            time.sleep(2)
        planner_args = ['--ros-args', '-p', 'use_sim_time:=true'] + sum([['-p', f'{k}:={v}'] for k, v in planner.items()], [])
        if drive == 'coverage':
            planner_p = start(['ros2', 'run', 'roomba_coverage', 'coverage_planner'] + planner_args,
                              os.path.join(d, 'planner.log'), env)
        recorder = start([sys.executable, os.path.join(HERE, 'sweep_recorder.py'), d, str(sim_s)],
                         os.path.join(d, 'recorder.log'), env)
        while recorder.poll() is None:
            if time.time() - t_start > wall_limit:
                status = 'timeout'
                break
            if log_has(launch_log, 'CRITICAL FAILURE'):
                status = 'nav2_crashed'
                break
            if cfg.get('stop_when_done') and log_has(os.path.join(d, 'planner.log'), 'nothing left to mow'):
                status = 'ok'
                result_note = 'planner finished'
                break
            time.sleep(5)
    finally:
        for p in (recorder, planner_p, launch):
            stop(p)
    result = {'status': status}
    if result_note:
        result['note'] = result_note
    time.sleep(2)   # the recorder saves on SIGINT; give it a moment
    rec = os.path.join(d, 'recorder.json')
    if os.path.exists(rec):
        result.update(json.load(open(rec)))
    elif status == 'ok':
        result['status'] = 'no_result'
    return result


def worker(run, cfg, out, slots):
    slot = slots.get()
    try:
        for attempt in range(int(cfg.get('retries', 1)) + 1):
            log(f'start  {run["name"]} (slot {slot}, attempt {attempt + 1})')
            result = run_once(run, cfg, out, slot)
            log(f'done   {run["name"]}: {result["status"]}, {result.get("final_percent", "-")}% mowed')
            if result['status'] == 'ok':
                break
        json.dump(result, open(os.path.join(out, 'runs', run['name'], 'result.json'), 'w'), indent=1)
        ttp = result.get('time_to_percent') or {}
        row = dict(run=run['name'], sweep=run['sweep'], value=run['value'], repeat=run['repeat'],
                   status=result['status'], final_percent=result.get('final_percent'),
                   sim_seconds=result.get('sim_seconds'), wall_seconds=result.get('wall_seconds'),
                   real_time_factor=result.get('real_time_factor'), distance_m=result.get('distance_m'),
                   **{f't{m}': ttp.get(str(m)) for m in (10, 25, 50, 75, 90)})
        with lock:
            path = os.path.join(out, 'results.csv')
            new = not os.path.exists(path)
            with open(path, 'a', newline='') as f:
                w = csv.DictWriter(f, fieldnames=CSV_FIELDS)
                if new:
                    w.writeheader()
                w.writerow(row)
    finally:
        slots.put(slot)


# ---------------------------------------------------------------- commands
def cmd_run(args):
    cfg = yaml.safe_load(open(args.config))
    if args.repeats:
        cfg['repeats'] = args.repeats
    if args.domain_base is not None:
        cfg['domain_id_base'] = args.domain_base
    os.makedirs(os.path.join(args.out, 'runs'), exist_ok=True)
    yaml.safe_dump(cfg, open(os.path.join(args.out, 'sweep.yaml'), 'w'), sort_keys=False)
    runs = expand(cfg)
    todo = [r for r in runs if not os.path.exists(os.path.join(args.out, 'runs', r['name'], 'result.json'))]
    if args.only:
        todo = [r for r in todo if re.search(args.only, r['name'])]
    n = int(args.parallel or cfg.get('parallel', 1))
    hours = len(todo) * float(cfg['sim_minutes']) / 60 / n
    log(f'{len(runs)} runs in the sweep, {len(todo)} left. {n} at a time, about {hours:.1f} h at real-time speed.')
    slots = queue.Queue()
    for s in range(n):
        slots.put(s)
    with ThreadPoolExecutor(max_workers=n) as pool:
        futures = [pool.submit(worker, r, cfg, args.out, slots) for r in todo]
        for f in futures:
            if f.exception():
                log(f'a run crashed the runner: {f.exception()!r}')
    log('sweep finished. Plot it with: python3 tools/sweep/plot_sweep.py ' + args.out)


def cmd_status(args):
    path = os.path.join(args.out, 'results.csv')
    cfg = yaml.safe_load(open(os.path.join(args.out, 'sweep.yaml')))
    total = len(expand(cfg))
    rows = list(csv.DictReader(open(path))) if os.path.exists(path) else []
    print(f'{len(rows)} of {total} runs finished')
    for r in rows:
        print(f'  {r["run"]:28s} {r["status"]:14s} {r["final_percent"] or "-":>7}%  rtf {r["real_time_factor"] or "-"}')
    running = [d for d in os.listdir(os.path.join(args.out, 'runs'))
               if not os.path.exists(os.path.join(args.out, 'runs', d, 'result.json'))]
    for d in running:
        tl = os.path.join(args.out, 'runs', d, 'timeline.csv')
        last = open(tl).read().strip().split('\n')[-1].split(',') if os.path.exists(tl) else None
        if last and last[0] != 't':
            print(f'  running {d}: sim {float(last[0]) / 60:.1f} min, {last[1]}% mowed')
        else:
            print(f'  running {d}: starting')


def cmd_list(args):
    cfg = yaml.safe_load(open(args.config))
    for r in expand(cfg):
        print(r['name'], json.dumps(r['changes']))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('command', choices=['run', 'status', 'list'])
    ap.add_argument('--config', default=os.path.join(HERE, 'sweep.yaml'))
    ap.add_argument('--out', default='sweep_results')
    ap.add_argument('--parallel', type=int, default=None)
    # to split one sweep over two runners: --only picks runs by name (regex), and the second
    # runner needs its own --domain-base so the two never share a ROS domain
    ap.add_argument('--repeats', type=int, default=None)
    ap.add_argument('--only', default=None)
    ap.add_argument('--domain-base', type=int, default=None)
    args = ap.parse_args()
    {'run': cmd_run, 'status': cmd_status, 'list': cmd_list}[args.command](args)


if __name__ == '__main__':
    main()
