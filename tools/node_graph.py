# draws the ROS 2 node graph of a running system with graphviz, like rqt_graph's "Nodes only" view
#   python3 tools/node_graph.py OUT_NAME        (writes OUT_NAME.dot, .png, .pdf)
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node

OUT = sys.argv[1] if len(sys.argv) > 1 else 'node_graph'
HIDE_TOPICS = ('/rosout', '/parameter_events', '/clock', '/tf', '/tf_static', '/diagnostics', '/bond')
HIDE_NODES = ('graph_dump', 'ros2cli', 'launch_ros', 'sweep_recorder', 'figure_recorder', 'rviz', 'lawn_rviz',
              'transform_listener', 'age_probe')
IDLE_CLIENTS = {'waypoint_follower', 'docking_server'}   # Nav2 clients that never send goals here
OURS = ('scan_filter', 'depth_to_scan', 'coverage_tracker', 'coverage_planner')
# grass cutting and roam/pattern driving from main (#9); drawn with a double outline
TEAM = ('grass_view_node', 'grass_robot_node', 'blade_switch', 'slam_pose_relay', 'grass_gz_bridge',
        'motion_control', 'depth_watch')


def keep_topic(t):
    return not (t in HIDE_TOPICS or '/_action/' in t or t.endswith('/transition_event') or '/_' in t)


def keep_node(n):
    return n and not any(n.startswith(h) for h in HIDE_NODES) and not n.startswith('_')


rclpy.init()
node = Node('graph_dump')
time.sleep(3.0)   # let discovery finish
edges = {}
actions = {}   # (client, server) -> action names; actions talk over hidden /_action/ topics
for topic, _ in node.get_topic_names_and_types():
    if topic.endswith('/_action/feedback'):
        name = topic[:-len('/_action/feedback')]
        servers = {i.node_name for i in node.get_publishers_info_by_topic(topic) if keep_node(i.node_name)}
        clients = {i.node_name for i in node.get_subscriptions_info_by_topic(topic) if keep_node(i.node_name)}
        # bt_navigator runs its trees in helper nodes named bt_navigator_*; draw them as bt_navigator
        clients = {'bt_navigator' if c.startswith('bt_navigator_') else c for c in clients} - IDLE_CLIENTS
        for c in clients:
            for sv in servers:
                if c != sv:
                    actions.setdefault((c, sv), []).append(name)
    if not keep_topic(topic):
        continue
    pubs = {i.node_name for i in node.get_publishers_info_by_topic(topic) if keep_node(i.node_name)}
    subs = {i.node_name for i in node.get_subscriptions_info_by_topic(topic) if keep_node(i.node_name)}
    for p in pubs:
        for s in subs:
            if p != s:
                edges.setdefault((p, s), []).append(topic)
node.destroy_node()
rclpy.shutdown()

lines = ['digraph ros {', '  rankdir=LR; nodesep=0.25; ranksep=0.6;',
         '  node [shape=ellipse, fontname="Helvetica", fontsize=11];',
         '  edge [fontname="Helvetica", fontsize=8, color="#444444"];']
names = sorted({n for e in list(edges) + list(actions) for n in e})
for n in names:
    style = (', style=filled, fillcolor="#d9d9d9"' if n in OURS else
             ', peripheries=2' if n in TEAM else '')
    lines.append(f'  "{n}" [label="{n}"{style}];')
for (p, s), topics in sorted(edges.items()):
    label = '\\n'.join(sorted(topics)[:3]) + ('\\n...' if len(topics) > 3 else '')
    lines.append(f'  "{p}" -> "{s}" [label="{label}"];')
for (c, sv), acts in sorted(actions.items()):
    label = '\\n'.join(a + ' (action)' for a in sorted(acts))
    lines.append(f'  "{c}" -> "{sv}" [label="{label}", style=dashed];')
lines.append('}')
open(OUT + '.dot', 'w').write('\n'.join(lines) + '\n')
for fmt in ('png', 'pdf'):
    subprocess.run(['dot', f'-T{fmt}', '-Gdpi=200', OUT + '.dot', '-o', f'{OUT}.{fmt}'], check=True)
print(f'{len(names)} nodes, {len(edges)} topic connections, {len(actions)} action connections -> {OUT}.png')
