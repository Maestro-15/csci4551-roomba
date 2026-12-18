# makes diagrams/slam_error_before_after.svg from the two timelines
# run from docs/devlog: python3 data/make_slam_chart.py
import re


def load(path):
    rows = []
    for line in open(path):
        m = re.search(r't=\s*([\d.]+).*odom err ([\d.]+) m.*slam err ([\d.]+) m', line)
        if m and float(m.group(1)) > 0:
            rows.append(tuple(map(float, m.groups())))
    return sorted(rows)


before = load('data/drift_timeline.txt')
after = load('data/drift_timeline_tuned.txt')

W, H = 900, 420
L, R, T, B = 70, 30, 60, 70
pw, ph = W - L - R, H - T - B
tmin = min(before[0][0], after[0][0])
tmax = max(before[-1][0], after[-1][0])
ymax = 1.0


def X(t):
    return L + (t - tmin) / (tmax - tmin) * pw


def Y(v):
    return T + ph - min(v, ymax) / ymax * ph


o = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" font-family="Helvetica, Arial, sans-serif" font-size="13">',
     f'<rect width="{W}" height="{H}" fill="#fff"/>',
     f'<text x="{L}" y="28" font-size="17" font-weight="bold" fill="#222">SLAM position error while mowing (Gazebo truth vs map to base_link)</text>',
     f'<text x="{L}" y="47" fill="#555">every 2 s, TF looked up at the Gazebo timestamp. Before: match every 0.5 m, search +-0.25 m. After: every 0.2 m, +-0.4 m.</text>']
for v in [0, 0.25, 0.5, 0.75, 1.0]:
    o.append(f'<line x1="{L}" y1="{Y(v):.1f}" x2="{L + pw}" y2="{Y(v):.1f}" stroke="#eee"/>')
    o.append(f'<text x="{L - 8}" y="{Y(v) + 4:.1f}" text-anchor="end" fill="#666">{v:.2f}</text>')
for t in range(20, int(tmax) + 1, 20):
    o.append(f'<text x="{X(t):.1f}" y="{T + ph + 18}" text-anchor="middle" fill="#666">{t}</text>')
o.append(f'<text x="{L + pw / 2}" y="{H - 22}" text-anchor="middle" fill="#444">sim time (s)</text>')
o.append(f'<text x="18" y="{T + ph / 2}" transform="rotate(-90 18 {T + ph / 2})" text-anchor="middle" fill="#444">error (m)</text>')
o.append(f'<line x1="{L}" y1="{T}" x2="{L}" y2="{T + ph}" stroke="#999"/>')
o.append(f'<line x1="{L}" y1="{T + ph}" x2="{L + pw}" y2="{T + ph}" stroke="#999"/>')
o.append(f'<line x1="{L}" y1="{Y(0.3):.1f}" x2="{L + pw}" y2="{Y(0.3):.1f}" stroke="#999" stroke-dasharray="4 4"/>')
o.append(f'<text x="{L + pw - 4}" y="{Y(0.3) - 5:.1f}" text-anchor="end" fill="#888" font-size="11">0.3 m</text>')
for i, (rows, color, name) in enumerate([(before, '#d9534f', 'before'), (after, '#2a7de1', 'after')]):
    pts = ' '.join(f'{X(t):.1f},{Y(s):.1f}' for t, _, s in rows)
    o.append(f'<polyline points="{pts}" fill="none" stroke="{color}" stroke-width="2.2"/>')
    mean = sum(s for *_, s in rows) / len(rows)
    worst = max(s for *_, s in rows)
    y = T + 12 + i * 20
    o.append(f'<line x1="{L + pw - 250}" y1="{y - 4}" x2="{L + pw - 225}" y2="{y - 4}" stroke="{color}" stroke-width="3"/>')
    o.append(f'<text x="{L + pw - 218}" y="{y}" fill="#222">{name}: mean {mean:.2f} m, worst {worst:.2f} m</text>')
o.append('</svg>')
open('diagrams/slam_error_before_after.svg', 'w').write('\n'.join(o))
