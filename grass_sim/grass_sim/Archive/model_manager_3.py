import rclpy
import xml.etree.ElementTree as ET
import subprocess
import time
import re
from rclpy.node import Node
from ros_gz_interfaces.srv import SpawnEntity, DeleteEntity
from pathlib import Path
from grass_sim.sdf_generator import generate_chunk_sdf

class ModelManagerNode(Node):
    
    def __init__(self):
        super().__init__('ModelManagerNode')
        self.world_name = 'lawn_world' # Use to change the world name
        self.bridge_processes = {} # Store bridge processes

        self.spawn_service = f'/world/{self.world_name}/create'
        self.delete_service = f'/world/{self.world_name}/remove'

        # Used to start bridges
        self.bridge_commands = {
            'spawn': [
                'ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
                f'{self.spawn_service}@ros_gz_interfaces/srv/SpawnEntity',
                '--ros-args', '-r', '__node:=spawn_bridge'
            ],
            'delete': [
                'ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
                f'{self.delete_service}@ros_gz_interfaces/srv/DeleteEntity',
                '--ros-args', '-r', '__node:=delete_bridge'
            ]
        }

        # Create service clients
        self.spawn_client = self.create_client(
            SpawnEntity, self.spawn_service
        )
        self.delete_client = self.create_client(
            DeleteEntity, self.delete_service
        )
  
        # Set chunk generation directory
        self.output_dir = (Path.home() / 'mower_ws' / 'build' / 'grass_sim' / 'generated_sdf')
        self.output_dir.mkdir(parents=True, exist_ok=True)

    # Used to check for Gazebo bridge processes. If not running it starts them.
    def bridge_check(self, bridge_name, client):
        # Check for availability
        if client.wait_for_service(timeout_sec=1.0):
            return True
        self.get_logger().warn(
            f'{bridge_name} service unavailable. Starting bridge.'
        )

         # Start bridge if it isn't already running
        process = self.bridge_processes.get(bridge_name)
        if process is None or process.poll() is not None:
            try:
                process = subprocess.Popen(
                    self.bridge_commands[bridge_name]
                )
                self.bridge_processes[bridge_name] = process
            except OSError as error:
                self.get_logger().error(
                    f'Could not start {bridge_name} bridge: {error}'
                )
                return False

         # Wait for service to become available
        if client.wait_for_service(timeout_sec=10.0):
            self.get_logger().info(
                f'{bridge_name} service is available.'
            )
            return True
        self.get_logger().error(
            f'Failed to start {bridge_name} bridge.'
        )
        self.stop_bridge(bridge_name)
        return False

    def stop_bridge(self, bridge_name):

        process = self.bridge_processes.pop(bridge_name, None)
        if process is not None and process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()

            self.get_logger().info(
                f'{bridge_name} bridge stopped.'
            )

    def sync_chunk_state(self, chunk):
        command = [
            'gz', 'service',
            '-s', f'/world/{self.world_name}/scene/info',
            '--reqtype', 'gz.msgs.Empty',
            '--reptype', 'gz.msgs.Scene',
            '--timeout', '3000',
            '--req', ''
        ]

        try:
            result = subprocess.run(
                command,
                capture_output=True,
                text=True,
                timeout=5.0
            )

        except (subprocess.TimeoutExpired, OSError) as error:
            self.get_logger().error(
                f'Failed to query Gazebo scene: {error}'
            )
            return None

        if result.returncode != 0:
            self.get_logger().error(
                f'Gazebo scene query failed: {result.stderr.strip()}'
            )
            return None

        # Extract model names from the Gazebo scene response
        model_names = re.findall(
            r'^\s*model\s*\{\s*\n\s*name:\s*"([^"]+)"',
            result.stdout,
            flags=re.MULTILINE
        )

        # Update local chunk state
        exists = chunk.model_name in model_names
        chunk.spawned = exists
        return exists

    def wait_for_chunk_state(self, chunk, expected_state, timeout=3.0):

        # Allow Gazebo time to update its scene after an operation
        start_time = time.monotonic()
        while time.monotonic() - start_time < timeout:
            exists = self.sync_chunk_state(chunk)
            if exists is None:
                return None
            if exists == expected_state:
                return True
            time.sleep(0.2)

        return False

    def spawn_chunk(self, chunk):

        exists = self.sync_chunk_state(chunk)
        if exists is None:
            return False
        if exists:
            self.get_logger().warn(
                f'{chunk.model_name} already exists in Gazebo'
            )
            return False

        # Generate SDF
        sdf = generate_chunk_sdf(chunk)
        # Sets SDF file name
        sdf_path = self.output_dir / f'{chunk.model_name}.sdf'
        # Save SDF file
        tree = ET.ElementTree(sdf)
        ET.indent(tree, space='  ')
        tree.write(sdf_path, encoding='unicode', xml_declaration=True)

         # Start spawn bridge in necessary
        if not self.bridge_check('spawn', self.spawn_client):
            return False

        try:
            # Create spawn request
            request = SpawnEntity.Request()
            request.entity_factory.sdf_filename = str(sdf_path)
            request.entity_factory.name = chunk.model_name
            future = self.spawn_client.call_async(request)
            rclpy.spin_until_future_complete(
                self, future, timeout_sec=15.0
            )

            if not future.done():
                self.get_logger().error(
                    f'Spawn request timed out for {chunk.model_name}'
                )
                return False

            response = future.result()
            if response is None or not response.success:
                self.get_logger().error(
                    f'Failed to spawn {chunk.model_name}'
                )
                return False

        finally:
            # Stop bridge if this node started it
            self.stop_bridge('spawn')

        # Verify that the model actually exists in Gazebo
        exists = self.wait_for_chunk_state(chunk, True)
        if exists is None or not exists:
            self.get_logger().error(
                f'{chunk.model_name} spawn could not be verified '
                'in Gazebo.'
            )
            return False
        self.get_logger().info(
            f'{chunk.model_name} spawned successfully!'
        )
        return True


    def delete_chunk(self, chunk):

        exists = self.sync_chunk_state(chunk)
        if exists is None:
            return False
        if not exists:
            self.get_logger().warn(
                f'{chunk.model_name} does not exist in Gazebo'
            )
            return True

        # Start delete bridge if necessary
        if not self.bridge_check('delete', self.delete_client):
            return False

        command = [
            'gz', 'service',
            '-s', f'/world/{self.world_name}/remove',
            '--reqtype', 'gz.msgs.Entity',
            '--reptype', 'gz.msgs.Boolean',
            '--timeout', '3000',
            '--req', f'name: "{chunk.model_name}", type: MODEL'
        ]
        
        try:
            result = subprocess.run(
                command,
                capture_output=True,
                text=True,
                timeout=5.0
            )
        except (subprocess.TimeoutExpired, OSError) as error:
            self.get_logger().error(f'Failed to delete {chunk.model_name}: {error}')
            return False

        if result.returncode != 0 or 'data: true' not in result.stdout:
            self.get_logger().error(
                f'Gazebo remove failed for {chunk.model_name}: '
                f'{result.stderr.strip() or result.stdout.strip()}'
            )
            return False

        # Verify that the model has actually disappeared
        exists = self.wait_for_chunk_state(chunk, False)
        if exists is None or exists:
            self.get_logger().error(
                f'{chunk.model_name} deletion could not be verified. '
                'The model may still exist in Gazebo.'
            )
            return False

        self.get_logger().info(
            f'{chunk.model_name} deleted successfully!'
        )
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

    def destroy_node(self):

        # Stop any bridges still running that this node started
        for bridge_name in list(self.bridge_processes):
            self.stop_bridge(bridge_name)

        super().destroy_node()