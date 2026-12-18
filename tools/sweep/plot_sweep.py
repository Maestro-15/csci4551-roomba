#!/usr/bin/env python3
# plots a finished (or half-finished) sweep
#   python3 tools/sweep/plot_sweep.py sweep_results [--long sweep_results_long] [--fig-dir docs/writeup/figures]
# writes accuracy_vs_params, time_to_cut, robot_motion (.png/.pdf) and summary.md into sweep_results/
# (or into --fig-dir). --long adds the long default run to the time-to-cut plot and the table.
import argparse
import csv
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

plt.rcParams['font.size'] = 10
plt.rcParams['savefig.dpi'] = 300
plt.rcParams['savefig.bbox'] = 'tight'

ap = argparse.ArgumentParser()
ap.add_argument('out', nargs='?', default='sweep_results')
ap.add_argument('--long', default=None)
ap.add_argument('--fig-dir', default=None)
ap.add_argument('--prefix', default='')
args = ap.parse_args()
OUT = args.out
FIG = args.fig_dir or OUT
STALL_SPEED = 0.02   # m/s; a whole sim-minute slower than this on average counts as stuck

# short labels for the x axis
LABELS = {'max_run': 'max run {v} m', 'goal_cost': 'goal cost {v}', 'max_turn_speed': 'turn {v} rad/s',
          'slam_match_every': 'SLAM match {v}', 'depth_veto': 'veto off'}


def load(d):
    cfg = yaml.safe_load(open(os.path.join(d, 'sweep.yaml')))
    path = os.path.join(d, 'results.csv')
    allrows = list(csv.DictReader(open(path))) if os.path.exists(path) else []
    for r in allrows:
        r['dir'] = d
    return cfg, allrows


cfg, allrows = load(OUT)
rows = [r for r in allrows if r['status'] == 'ok']
sim_min = float(cfg['sim_minutes'])
long_rows, long_min = [], None
if args.long:
    lcfg, lrows = load(args.long)
    long_min = float(lcfg['sim_minutes'])
    long_rows = [r for r in lrows if r['status'] in ('ok', 'timeout')]
    if not long_rows:   # still running: use what is there so far
        long_rows = [dict(run=d, dir=args.long, sweep='default', status='running')
                     for d in sorted(os.listdir(os.path.join(args.long, 'runs')))]


def save(fig, name):
    for ext in ('png', 'pdf'):
        fig.savefig(os.path.join(FIG, args.prefix + name + '.' + ext))
    plt.close(fig)
    print('wrote', os.path.join(FIG, args.prefix + name))


def timeline(r):
    return np.genfromtxt(os.path.join(r['dir'], 'runs', r['run'], 'timeline.csv'), delimiter=',', names=True)


def stalled_minutes(tl):
    m = np.floor(tl['t'] / 60).astype(int)
    return sum(1 for b in np.unique(m) if np.mean(np.abs(tl['speed'][m == b])) < STALL_SPEED)


def aborted_goals(r):
    path = os.path.join(r['dir'], 'runs', r['run'], 'planner.log')
    if not os.path.exists(path):
        return None, None
    text = open(path, errors='ignore').read()
    return text.count('next goal'), text.count('status 6')


def label(sweep, value):
    if sweep == 'default':
        return 'default'
    return LABELS.get(sweep, sweep + ' {v}').format(v=value)


# ---------------------------------------------------------------- accuracy vs parameters
def accuracy_vs_params():
    sweeps = cfg.get('sweeps', {})
    if not sweeps:
        return
    groups = [('default', None)]
    for name, spec in sweeps.items():
        groups += [(name, str(v)) for v in spec['values']]
    vals = [[float(r['final_percent']) for r in rows
             if r['sweep'] == g and (g == 'default' or r['value'] == v)] for g, v in groups]
    keep = [i for i, v in enumerate(vals) if v]
    groups, vals = [groups[i] for i in keep], [vals[i] for i in keep]
    xs = np.arange(len(groups))
    means = [np.mean(v) for v in vals]
    fig, ax = plt.subplots(figsize=(max(6, 0.75 * len(groups) + 1.5), 3.8))
    ax.bar(xs, means, color=['C1' if g == 'default' else 'C0' for g, _ in groups], width=0.6)
    for x, v in zip(xs, vals):
        ax.plot([x] * len(v), v, 'k.', ms=6)
    if vals and groups[0][0] == 'default':
        lo, hi = min(vals[0]), max(vals[0])
        ax.axhspan(lo, hi, color='C1', alpha=0.15, lw=0)
    ax.set_xticks(xs)
    ax.set_xticklabels([label(g, v) for g, v in groups], rotation=30, ha='right')
    ax.set_ylabel(f'Area mowed after {sim_min:.0f} min (%)')
    ax.set_ylim(0, 100)
    ax.grid(axis='y', alpha=0.3)
    fig.tight_layout()
    save(fig, 'accuracy_vs_params')


# ---------------------------------------------------------------- time to cut
def time_to_cut():
    defaults = [r for r in rows if r['sweep'] == 'default']
    if not defaults and not long_rows:
        return
    xmax = long_min or sim_min
    fig, ax = plt.subplots(figsize=(6.5, 4))
    for i, r in enumerate(defaults):
        tl = timeline(r)
        ax.plot(tl['t'] / 60, tl['percent'], color='0.55', lw=1,
                label=f'{sim_min:.0f} min runs' if i == 0 else None)
    for i, r in enumerate(long_rows):
        tl = timeline(r)
        ax.plot(tl['t'] / 60, tl['percent'], color='C0', lw=1.6,
                label=f'{long_min:.0f} min run' if i == 0 else None)
    ax.set_xlabel('Sim time (min)')
    ax.set_ylabel('Area mowed (%)')
    ax.set_xlim(0, xmax)
    ax.set_ylim(0, 100)
    ax.grid(alpha=0.3)
    ax.legend(loc='lower right')
    fig.tight_layout()
    save(fig, 'time_to_cut')


# ---------------------------------------------------------------- robot motion
def robot_motion():
    src = long_rows or [r for r in rows if r['sweep'] == 'default']
    if not src:
        return
    tl = timeline(src[0])
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.5))
    ax = axs[0]
    sc = ax.scatter(tl['x'], tl['y'], c=tl['t'] / 60, s=4, cmap='viridis')
    ax.plot(tl['x'], tl['y'], 'k-', lw=0.3, alpha=0.5)
    ax.add_patch(plt.Rectangle((-4, -4), 8, 8, fill=False, edgecolor='gray'))
    fig.colorbar(sc, ax=ax, label='Sim time (min)')
    ax.set_aspect('equal')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.set_title('(a)')
    ax.grid(alpha=0.3)
    ax = axs[1]
    ax.plot(tl['t'] / 60, tl['speed'], lw=0.6)
    ax.set_xlabel('Sim time (min)')
    ax.set_ylabel('Speed (m/s)')
    ax.set_title('(b)')
    ax.grid(alpha=0.3)
    fig.tight_layout()
    save(fig, 'robot_motion')


# ---------------------------------------------------------------- table
def summary():
    def mins(v):
        return f'{float(v) / 60:.1f}' if v not in ('', 'None', None) else '-'

    lines = [f'# Sweep results ({len(rows)} finished runs, {sim_min:.0f} min of sim time each)', '',
             '| Run | Mowed (%) | Time to 25% (min) | Time to 50% (min) | Distance (m) | Stuck (min) '
             '| Goals sent / aborted | Real-time factor |',
             '|---|---|---|---|---|---|---|---|']
    order = {'default': 0, **{k: i + 1 for i, k in enumerate(cfg.get('sweeps', {}))}}
    for r in sorted(rows, key=lambda r: (order.get(r['sweep'], 99), str(r['value']), r['repeat'])):
        tl = timeline(r)
        sent, aborted = aborted_goals(r)
        lines.append(f'| {label(r["sweep"], r["value"])} (run {r["repeat"]}) | {float(r["final_percent"]):.1f} '
                     f'| {mins(r["t25"])} | {mins(r["t50"])} | {float(r["distance_m"]):.0f} | {stalled_minutes(tl)} '
                     f'| {sent} / {aborted} | {float(r["real_time_factor"]):.2f} |')
    skipped = [r['run'] for r in allrows if r['status'] != 'ok']
    if skipped:
        lines += ['', 'Not counted (status not ok): ' + ', '.join(skipped)]
    for r in long_rows:
        tl = timeline(r)
        reach = {m: next((t / 60 for t, p in zip(tl['t'], tl['percent']) if p >= m), None) for m in (25, 50, 75, 90)}
        sent, aborted = aborted_goals(r)
        lines += ['', f'## Long default run ({r["status"]}, {tl["t"][-1] / 60:.1f} of {long_min:.0f} sim min)', '',
                  f'Final {tl["percent"][-1]:.1f}% mowed. ' +
                  ', '.join(f'{m}% at {v:.1f} min' if v else f'{m}% not reached' for m, v in reach.items()) +
                  f'. Stuck for {stalled_minutes(tl)} min. Goals sent / aborted: {sent} / {aborted}.']
    open(os.path.join(FIG, args.prefix + 'summary.md'), 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))


if __name__ == '__main__':
    accuracy_vs_params()
    time_to_cut()
    robot_motion()
    summary()
