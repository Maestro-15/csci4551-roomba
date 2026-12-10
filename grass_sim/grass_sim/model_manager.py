import rclpy
import xml.etree.ElementTree as ET
import subprocess
import re
from rclpy.node import Node
from pathlib import Path
from grass_sim.sdf_generator import generate_chunk_mesh, gen_element_chunk_sdf, gen_mesh_chunk_sdf
from ament_index_python.packages import get_package_share_directory

class ModelManagerNode(Node):
    
    def __init__(self):
        super().__init__('ModelManagerNode')
        self.world_name = 'lawn_world' # Use to change the world name

        # Set chunk generation directory
        self.output_dir = (Path.home() / 'mower_ws' / 'build' / 'grass_sim' / 'generated_sdf')
        self.output_dir.mkdir(parents=True, exist_ok=True)

        # Package resource directory
        self.package_dir = Path(get_package_share_directory('grass_sim'))

        # Grass texture locations
        self.texture_dir = (
            self.package_dir /
            'worlds' /
            'lawn_world' /
            'media' /
            'textures'
        )
        self.texture_size = 2.0
        self.diffuse_texture = (self.texture_dir / 'Grass_Texture.png')
        self.normal_texture = (self.texture_dir / 'Grass_Normal.png')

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

    def spawn_chunk(self, chunk, representation="mesh"):

        # Checks if chunk already exists
        if self.chunk_check(chunk):
            self.get_logger().warn(f'{chunk.model_name} already exists')
            return False
        # Generate chunk based on representation
        if representation == "mesh":

            # Generate one OBJ containing all cells
            mesh_path = self.output_dir / f'{chunk.model_name}.obj'
            generate_chunk_mesh(chunk, mesh_path)
            sdf = gen_mesh_chunk_sdf(
                chunk,
                mesh_path,
                self.diffuse_texture
            )
        elif representation == "element":
            # Generate individual cell OBJ meshes
            sdf = gen_element_chunk_sdf(
                chunk,
                self.diffuse_texture,
                mesh_dir=self.output_dir
            )
        else:
            self.get_logger().error(
                f'Invalid chunk representation: {representation}'
            )
            return False

        # Write SDF file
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
        if result is None or result.returncode != 0 or 'data: true' not in result.stdout:
            self.get_logger().error(f'Failed to spawn {chunk.model_name}')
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

    def spawn_chunks(self, chunks, representation="mesh"):
        success_count = sum(self.spawn_chunk(chunk, representation) for chunk in chunks)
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