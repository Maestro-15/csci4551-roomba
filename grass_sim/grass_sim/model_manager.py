import rclpy
from rclpy.node import Node
from ros_gz_interfaces.srv import SpawnEntity
from pathlib import Path
import xml.etree.ElementTree as ET
from grass_sim.sdf_generator import generate_chunk_sdf
from ament_index_python.packages import get_package_share_directory

class ModelManagerNode(Node):
    
    def __init__(self):
        super().__init__('ModelManagerNode')

        self.spawn_client = self.create_client(
                    SpawnEntity,
                    '/world/lawn_world/create'
                )
        # Set chunk generation directory
        self.output_dir = Path(get_package_share_directory('grass_sim')) / 'generated_sdf'
        self.output_dir.mkdir(parents=True, exist_ok=True)

    def spawn_chunk(self, chunk):

        # Generate SDF
        sdf = generate_chunk_sdf(chunk)
        # Sets SDF file name
        sdf_path = self.output_dir / f'grass_chunk_{chunk.row}_{chunk.column}.sdf'
        # Save SDF file
        tree = ET.ElementTree(sdf)
        ET.indent(tree, space='  ')
        tree.write(sdf_path, encoding='unicode', xml_declaration=True)

        # Check for Gazebo spawn service
        if not self.spawn_client.wait_for_service(timeout_sec=10.0):
            self.get_logger().error('Gazebo spawn service unavailable')
            return False

        # Create request
        request = SpawnEntity.Request()
        request.entity_factory.sdf_filename = str(sdf_path)

        # Send request and wait for response
        future = self.spawn_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        # Check result
        response = future.result()
        if response is None:
            self.get_logger().error('No response from Gazebo')
            return False
        if response.success:
            self.get_logger().info('Grass chunk spawned successfully!')
            return True
        self.get_logger().error('Failed to spawn grass chunk')
        return False
    