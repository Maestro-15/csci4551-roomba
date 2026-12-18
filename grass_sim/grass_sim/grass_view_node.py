import tempfile
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import DeleteEntity, SpawnEntity

from grass_msgs.msg import GrassCellUpdateArray
from grass_sim.config_loader import load_config, load_heightmap
from grass_sim.grass_grid import generate_cell_grid, generate_chunk_grid
from grass_sim.sdf_generator import write_cell_obj

MOWED_COLOR = '0.55 0.72 0.25 1'


class GrassViewNode(Node):

    def __init__(self):
        super().__init__('grass_view_node')
        self.declare_parameter('world_name', 'lawn_world')
        self.declare_parameter('redraw_period', 0.5)
        world = str(self.get_parameter('world_name').value)

        self.config = load_config()
        heightmap = load_heightmap(self.config)
        self.cell_grid = generate_cell_grid(self.config, heightmap)
        chunk_grid = generate_chunk_grid(self.cell_grid, self.config)
        self.chunks = {(c.row, c.column): c for row in chunk_grid for c in row}
        self.chunk_w = self.config['grass']['chunk_cells']['x']
        self.chunk_h = self.config['grass']['chunk_cells']['y']

        self.texture = (Path(get_package_share_directory('grass_sim')) / 'worlds'
                        / 'lawn_world' / 'media' / 'textures' / 'Grass_Texture.png')
        self.out_dir = Path(tempfile.mkdtemp(prefix='grass_view_'))

        self.spawn_cli = self.create_client(SpawnEntity, f'/world/{world}/create')
        self.remove_cli = self.create_client(DeleteEntity, f'/world/{world}/remove')

        self.version = {}
        self.live_name = {}
        self.busy = {}
        self.live_version = {}
        self.sent = {}
        self.max_in_flight = 4
        self.stale = {}
        self.dirty = set(self.chunks)
        self.ready = False

        self.create_subscription(
            GrassCellUpdateArray, '/grass/cell_updates', self.on_updates, 100)
        self.create_timer(
            float(self.get_parameter('redraw_period').value), self.redraw)
        self.get_logger().info(
            f'{len(self.chunks)} chunks, meshes in {self.out_dir}')

    def on_updates(self, msg):
        for u in msg.cells:
            if 0 <= u.row < len(self.cell_grid) and 0 <= u.column < len(self.cell_grid[0]):
                cell = self.cell_grid[u.row][u.column]
                if u.state > cell.state:
                    cell.set_state(u.state, self.config)
                    self.dirty.add((u.row // self.chunk_h, u.column // self.chunk_w))

    def redraw(self):
        if not self.ready:
            if not (self.spawn_cli.service_is_ready() and self.remove_cli.service_is_ready()):
                self.get_logger().info('Waiting for Gazebo...', throttle_duration_sec=5)
                return
            self.ready = True
            self.get_logger().info('Gazebo is up, spawning grass')
        self.retry_removes()
        now = time.monotonic()
        for key, (v, sent) in list(self.busy.items()):
            if now - sent > 4.0:
                self.get_logger().warn(f'No answer spawning chunk {key} v{v}, retrying')
                del self.busy[key]
                self.dirty.add(key)
        for key in sorted(self.dirty - self.busy.keys()):
            if len(self.busy) >= self.max_in_flight:
                break
            self.dirty.discard(key)
            self.spawn_version(key)

    def spawn_version(self, key):
        chunk = self.chunks[key]
        v = self.version.get(key, -1) + 1
        self.version[key] = v
        name = f'grass_chunk_{key[0]}_{key[1]}_v{v}'
        chunk.model_name = name
        sdf = ET.Element('sdf', version='1.9')
        model = ET.SubElement(sdf, 'model', name=name)
        ET.SubElement(model, 'static').text = 'true'
        link = ET.SubElement(model, 'link', name='body')
        uncut = [c for c in chunk.cells if c.state == 0]
        cut = [c for c in chunk.cells if c.state != 0]
        for part, cells in (('uncut', uncut), ('cut', cut)):
            if not cells:
                continue
            mesh_path = self.out_dir / f'{name}_{part}.obj'
            with open(mesh_path, 'w') as mesh:
                offsets = (0, 0, 0)
                for cell in cells:
                    offsets = write_cell_obj(mesh, cell, *offsets)
            visual = ET.SubElement(link, 'visual', name=part)
            ET.SubElement(visual, 'cast_shadows').text = 'false'
            ET.SubElement(ET.SubElement(ET.SubElement(visual, 'geometry'), 'mesh'),
                          'uri').text = str(mesh_path)
            material = ET.SubElement(visual, 'material')
            color = '1 1 1 1' if part == 'uncut' else MOWED_COLOR
            ET.SubElement(material, 'ambient').text = color
            ET.SubElement(material, 'diffuse').text = color
            ET.SubElement(material, 'specular').text = '0 0 0 1'
            metal = ET.SubElement(ET.SubElement(material, 'pbr'), 'metal')
            if part == 'uncut':
                ET.SubElement(metal, 'albedo_map').text = str(self.texture)
            ET.SubElement(metal, 'roughness').text = '1.0'
            ET.SubElement(metal, 'metalness').text = '0.0'
        sdf_path = self.out_dir / f'{name}.sdf'
        ET.ElementTree(sdf).write(sdf_path, encoding='unicode', xml_declaration=True)

        req = SpawnEntity.Request()
        req.entity_factory.name = name
        req.entity_factory.sdf_filename = str(sdf_path)
        self.busy[key] = (v, time.monotonic())
        self.sent.setdefault(key, {})[v] = name
        future = self.spawn_cli.call_async(req)
        future.add_done_callback(lambda f, k=key, n=name, v=v: self.on_spawned(f, k, n, v))

    def remove_model(self, name):
        now = time.monotonic()
        self.stale.setdefault(name, [now, now])[1] = now
        req = DeleteEntity.Request()
        req.entity.name = name
        req.entity.type = Entity.MODEL
        self.remove_cli.call_async(req).add_done_callback(
            lambda f, n=name: self.on_removed(f, n))

    def on_removed(self, future, name):
        if future.result() is not None and future.result().success:
            self.stale.pop(name, None)

    def retry_removes(self):
        now = time.monotonic()
        for name, (first, last) in list(self.stale.items()):
            if now - first > 30.0:
                self.stale.pop(name)
            elif now - last > 2.0:
                self.remove_model(name)

    def on_spawned(self, future, key, name, v):
        if self.busy.get(key, (None,))[0] == v:
            del self.busy[key]
        ok = future.result() is not None and future.result().success
        if not ok:
            self.get_logger().warn(f'Spawn of {name} failed, will retry')
            self.dirty.add(key)
            return
        if v < self.live_version.get(key, -1):
            self.remove_model(name)
            self.sent.get(key, {}).pop(v, None)
            return
        first = key not in self.live_name
        self.live_name[key] = name
        self.live_version[key] = v
        sent = self.sent.get(key, {})
        for old_v in [ov for ov in sent if ov < v]:
            self.remove_model(sent.pop(old_v))
        if first and len(self.live_name) == len(self.chunks):
            self.get_logger().info('All grass chunks spawned')
            self.refresh_timer = self.create_timer(5.0, self.refresh_all)

    def refresh_all(self):
        self.refresh_timer.cancel()
        self.dirty.update(self.chunks)
        self.get_logger().info('Redrawing all chunks once so they render evenly')

def main(args=None):
    rclpy.init(args=args)
    node = GrassViewNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
