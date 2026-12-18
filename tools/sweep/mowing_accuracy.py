#!/usr/bin/env python3
# How many cells the coverage tracker counted as mowed really were mowed?
#   python3 tools/sweep/mowing_accuracy.py sweep_results_finish/runs/default_r1
#   python3 tools/sweep/mowing_accuracy.py <a run folder from ../FinalProject-writeup/scripts/record_run.py>
# Needs the tracker's last grid (coverage_grid.npz) and the real path from Gazebo
# (truth.csv from sweep_recorder.py, or poses.csv from record_run.py).
# A cell counts as really mowed if the real path passed within --radius of its centre, the same
# rule the tracker uses with the SLAM pose. Prints the table and writes mowing_accuracy.json.
import argparse
import json
import os

import numpy as np

MOWED, FREE = 50, 0

ap = argparse.ArgumentParser()
ap.add_argument('run_dir')
ap.add_argument('--radius', type=float, default=0.2, help='mow radius (m), coverage_tracker mow_radius')
ap.add_argument('--start', type=float, nargs=2, default=(0.0, 0.0), help='spawn point, if the path starts late')
args = ap.parse_args()

g = np.load(os.path.join(args.run_dir, 'coverage_grid.npz'))
grid, res, ox, oy = g['data'], float(g['res']), float(g['ox']), float(g['oy'])
if os.path.exists(os.path.join(args.run_dir, 'truth.csv')):
    p = np.genfromtxt(os.path.join(args.run_dir, 'truth.csv'), delimiter=',', names=True)
    tx, ty = p['x'], p['y']
else:
    p = np.genfromtxt(os.path.join(args.run_dir, 'poses.csv'), delimiter=',', names=True)
    tx, ty = p['true_x'], p['true_y']
tx, ty = np.r_[args.start[0], tx], np.r_[args.start[1], ty]

# fill in the path every 2 cm so fast stretches don't skip cells
seg = np.hypot(np.diff(tx), np.diff(ty))
pts = [np.c_[tx[:1], ty[:1]]]
for i, d in enumerate(seg):
    f = np.linspace(0, 1, max(1, int(d / 0.02)) + 1)[1:]
    pts.append(np.c_[tx[i] + f * (tx[i + 1] - tx[i]), ty[i] + f * (ty[i + 1] - ty[i])])
pts = np.vstack(pts)

ny, nx = grid.shape
truth = np.zeros_like(grid, dtype=bool)
r = args.radius
for x, y in pts[::1]:
    c0, c1 = int(np.floor((x - r - ox) / res)), int(np.floor((x + r - ox) / res))
    r0, r1 = int(np.floor((y - r - oy) / res)), int(np.floor((y + r - oy) / res))
    for row in range(max(r0, 0), min(r1, ny - 1) + 1):
        for col in range(max(c0, 0), min(c1, nx - 1) + 1):
            if (ox + (col + 0.5) * res - x) ** 2 + (oy + (row + 0.5) * res - y) ** 2 <= r * r:
                truth[row, col] = True

believed = grid == MOWED
lawn = believed | (grid == FREE)          # cells the tracker thinks are grass (mowed or not)
wrong = believed & ~truth                 # counted as mowed, never driven over
missed = truth & lawn & ~believed         # driven over, not counted
out = {
    'cells_on_lawn': int(lawn.sum()),
    'counted_mowed': int(believed.sum()),
    'counted_but_not_mowed': int(wrong.sum()),
    'counted_but_not_mowed_pct': round(100 * wrong.sum() / max(1, believed.sum()), 1),
    'mowed_but_not_counted': int(missed.sum()),
    'reported_pct': round(100 * believed.sum() / max(1, lawn.sum()), 1),
    'true_pct': round(100 * (truth & lawn).sum() / max(1, lawn.sum()), 1),
    'radius_m': r,
    'path_points': int(len(tx)),
}
json.dump(out, open(os.path.join(args.run_dir, 'mowing_accuracy.json'), 'w'), indent=1)
print(f"lawn cells                     {out['cells_on_lawn']}")
print(f"counted as mowed               {out['counted_mowed']}  ({out['reported_pct']}% of lawn)")
print(f"  of those, never driven over  {out['counted_but_not_mowed']}  ({out['counted_but_not_mowed_pct']}%)")
print(f"driven over but not counted    {out['mowed_but_not_counted']}")
print(f"really mowed                   {out['true_pct']}% of lawn")
np.savez(os.path.join(args.run_dir, 'mowing_accuracy_cells.npz'), believed=believed, truth=truth, lawn=lawn,
         res=res, ox=ox, oy=oy)
