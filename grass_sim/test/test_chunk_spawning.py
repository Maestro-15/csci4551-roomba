import rclpy
from rclpy.node import Node
from pathlib import Path
import xml.etree.ElementTree as ET

from ros_gz_interfaces.srv import SpawnEntity

from grass_sim.config_loader import load_config, load_heightmap
from grass_sim.grass_grid import generate_cell_grid, generate_chunk_grid
from grass_sim.sdf_generator import generate_chunk_sdf


class GrassTestNode(Node):

    def __init__(self):
        super().__init__('grass_test_node')

        self.spawn_client = self.create_client(
            SpawnEntity,
            '/world/lawn_world/create'
        )

    def spawn_chunk(self, sdf_path):

        self.get_logger().info('Waiting for Gazebo spawn service...')

        if not self.spawn_client.wait_for_service(timeout_sec=10.0):
            self.get_logger().error(
                'Gazebo spawn service was not found!'
            )
            return False

        request = SpawnEntity.Request()
        request.entity_factory.sdf_filename = str(sdf_path)

        self.get_logger().info(f'Spawning: {sdf_path}')

        future = self.spawn_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        if future.result() is None:
            self.get_logger().error('Spawn service call failed.')
            return False

        response = future.result()

        if response.success:
            self.get_logger().info('Grass chunk spawned successfully!')
            return True

        self.get_logger().error(
            f'Gazebo failed: {response.status_message}'
        )
        return False


def main():

    rclpy.init()
    node = GrassTestNode()

    try:

        # Load configuration and heightmap
        config = load_config()
        heightmap = load_heightmap(config)

        # Generate grids
        cell_grid = generate_cell_grid(config, heightmap)
        chunk_grid = generate_chunk_grid(cell_grid, config)

        # Select chunk
        chunk_row = 0
        chunk_column = 0

        chunk = chunk_grid[chunk_row][chunk_column]

        node.get_logger().info(
            f'Generating chunk ({chunk_row}, {chunk_column}) '
            f'with {len(chunk.cells)} cells'
        )

        # Generate SDF
        sdf = generate_chunk_sdf(chunk)

        # Save SDF to requested directory
        output_dir = Path.home() / 'mower_ws/src/grass_sim/generated_sdf'
        output_dir.mkdir(parents=True, exist_ok=True)

        sdf_path = output_dir / (
            f'grass_chunk_{chunk_row}_{chunk_column}.sdf'
        )

        tree = ET.ElementTree(sdf)
        ET.indent(tree, space='  ')
        tree.write(
            sdf_path,
            encoding='unicode',
            xml_declaration=True
        )

        node.get_logger().info(f'SDF saved: {sdf_path}')

        # Spawn into Gazebo
        node.spawn_chunk(sdf_path)

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
