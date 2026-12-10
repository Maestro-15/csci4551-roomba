import rclpy
import xml.etree.ElementTree as ET
import subprocess
import re
from rclpy.node import Node
from pathlib import Path
from grass_sim.sdf_generator import generate_chunk_mesh, generate_chunk_sdf

class ModelManagerNode(Node):
    
    def __init__(self):
        super().__init__('ModelManagerNode')
        self.world_name = 'lawn_world' # Use to change the world name

        # Set chunk generation directory
        self.output_dir = (Path.home() / 'mower_ws' / 'build' / 'grass_sim' / 'generated_sdf')
        self.output_dir.mkdir(parents=True, exist_ok=True)

    # Builds and executes a Gazebo transport service request
    def run_service(self, service, reqtype, resptype, request):
        command = [
            'gz', 'service',
            '-s', service,
            '--reqtype', reqtype,
            '--reptype', resptype,
            '--timeout', '3000',
            '--req', request
        ]
        try:
            return subprocess.run(
                command,
                capture_output=True,
                text=True,
                timeout=5.0
            )
        except (subprocess.TimeoutExpired, OSError) as error:
            self.get_logger().error(
                f'Failed calling {service}: {error}'
            )
            return None

    # Checks the world data for what chunks exist
    def chunk_check(self, chunk):
        result = self.run_service(
            service=f'/world/{self.world_name}/scene/info',
            reqtype='gz.msgs.Empty',
            resptype='gz.msgs.Scene',
            request=''
        )
        if result is None:
            return None

        # Error handling
        if result.returncode != 0:
            self.get_logger().error(
                f'Gazebo scene query failed: {result.stderr.strip()}'
            )
            return None
        exists = (
            bool(re.search(rf'\bname:\s*"{re.escape(chunk.model_name)}"', result.stdout))
            or f'name: "{chunk.model_name}"' in result.stdout
        )
        chunk.spawned = exists
        return exists

    def spawn_chunk(self, chunk):

        # Checks if chunk already exists
        exists = self.chunk_check(chunk)
        if exists is None:
            return False
        if exists:
            self.get_logger().warn(f'{chunk.model_name} already exists in Gazebo')
            return False

        # Generate SDF
        sdf = generate_chunk_sdf(chunk)
        sdf_path = self.output_dir / f'{chunk.model_name}.sdf'
        tree = ET.ElementTree(sdf)
        ET.indent(tree, space='  ')
        tree.write(sdf_path, encoding='unicode', xml_declaration=True)

        # Constructs transport service request
        result = self.run_service(
            service=f'/world/{self.world_name}/create',
            reqtype='gz.msgs.EntityFactory',
            resptype='gz.msgs.Boolean',
            request=f'sdf_filename: "{sdf_path}", name: "{chunk.model_name}"'
        )

        # Error handling
        if result is None:
            return False
        if result.returncode != 0 or 'data: true' not in result.stdout:
            self.get_logger().error(
                f'Gazebo create failed for {chunk.model_name}: '
                f'{result.stderr.strip() or result.stdout.strip()}'
            )
            return False

        chunk.spawned = True
        self.get_logger().info(f'{chunk.model_name} spawned successfully!')
        return True


    def delete_chunk(self, chunk):

        # Checks if chunk is missing
        exists = self.chunk_check(chunk)
        if exists is None:
            return False
        if not exists:
            self.get_logger().warn(f'{chunk.model_name} does not exist in Gazebo')
            return True

        # Constructs transport service request
        result = self.run_service(
            service=f'/world/{self.world_name}/remove',
            reqtype='gz.msgs.Entity',
            resptype='gz.msgs.Boolean',
            request=f'name: "{chunk.model_name}", type: MODEL'
        )

        # Error handling
        if result is None:
            return False
        if result.returncode != 0 or 'data: true' not in result.stdout:
            self.get_logger().error(
                f'Gazebo remove failed for {chunk.model_name}: '
                f'{result.stderr.strip() or result.stdout.strip()}'
            )
            return False

        chunk.spawned = False
        self.get_logger().info(f'{chunk.model_name} deleted successfully!')
        return True

    def spawn_chunks(self, chunks):
        success_count = sum(self.spawn_chunk(chunk) for chunk in chunks)
        self.get_logger().info(
            f'Successfully processed {success_count}/{len(chunks)} '
            'spawn requests.'
        )
        return success_count

    def delete_chunks(self, chunks):
        success_count = sum(self.delete_chunk(chunk) for chunk in chunks)
        self.get_logger().info(
            f'Successfully processed {success_count}/{len(chunks)} '
            'delete requests.'
        )
        return success_count