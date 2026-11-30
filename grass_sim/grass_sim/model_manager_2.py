import os
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from ros_gz_interfaces.srv import SpawnEntity, DeleteEntity

from grass_sim.sdf_generator import generate_chunk_sdf


class ModelManager:
    """
    Manages spawning, removing, and tracking grass chunks in Gazebo.
    """

    def __init__(
        self,
        node,
        config,
        chunk_grid,
        world_name='lawn_world',
        output_dir=None,
    ):
        self.node = node
        self.config = config
        self.chunk_grid = chunk_grid
        self.world_name = world_name

        # Directory where generated SDF files are stored
        if output_dir is None:
            package_path = Path(get_package_share_directory('grass_sim'))
            output_dir = package_path / 'generated_sdf'

        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)

        # World dimensions
        self.world_width = config['terrain']['size']['x']
        self.world_height = config['terrain']['size']['y']

        # Cell dimensions
        self.cell_size = config['grass']['cell_size']

        # Chunk dimensions in cells
        self.chunk_cells_x = config['grass']['chunk_cells']['x']
        self.chunk_cells_y = config['grass']['chunk_cells']['y']

        # Chunk dimensions in meters
        self.chunk_width = self.chunk_cells_x * self.cell_size
        self.chunk_height = self.chunk_cells_y * self.cell_size

        # Number of chunks in each direction
        self.num_chunk_rows = (
            max((chunk['row'] for chunk in chunk_grid), default=-1) + 1
        )

        self.num_chunk_columns = (
            max((chunk['column'] for chunk in chunk_grid), default=-1) + 1
        )

        # Track currently spawned chunks
        # Key: (chunk_row, chunk_column)
        # Value: Gazebo model name
        self.active_chunks = {}

        # Gazebo service clients
        self.spawn_client = node.create_client(
            SpawnEntity,
            f'/world/{world_name}/create'
        )

        self.delete_client = node.create_client(
            DeleteEntity,
            f'/world/{world_name}/remove'
        )

    # ---------------------------------------------------------
    # Coordinate conversion
    # ---------------------------------------------------------

    def world_to_chunk(self, x, y):
        """
        Converts world coordinates into chunk-array indices.

        World origin is at the center.
        Chunk-array origin is at the top-left.
        """

        column = math.floor(
            (x + self.world_width / 2) / self.chunk_width
        )

        row = math.floor(
            (self.world_height / 2 - y) / self.chunk_height
        )

        # Reject positions outside the world
        if not (
            0 <= row < self.num_chunk_rows
            and 0 <= column < self.num_chunk_columns
        ):
            return None

        return row, column

    # ---------------------------------------------------------
    # Chunk lookup
    # ---------------------------------------------------------

    def get_chunk(self, row, column):
        """
        Retrieves a chunk from the chunk_grid using its indices.
        """

        for chunk in self.chunk_grid:
            if chunk['row'] == row and chunk['column'] == column:
                return chunk

        return None

    # ---------------------------------------------------------
    # Spawn chunk
    # ---------------------------------------------------------

    def spawn_chunk(self, chunk):
        """
        Generates and spawns a grass chunk in Gazebo.
        """

        row = chunk['row']
        column = chunk['column']

        chunk_index = (row, column)

        if chunk_index in self.active_chunks:
            return False

        model_name = f'grass_chunk_{row}_{column}'

        # Generate SDF
        sdf_path = generate_chunk_sdf(
            chunk,
            self.output_dir,
            model_name
        )

        # Read SDF
        with open(sdf_path, 'r', encoding='utf-8') as sdf_file:
            sdf_string = sdf_file.read()

        # Create request
        request = SpawnEntity.Request()
        request.entity_factory.name = model_name
        request.entity_factory.sdf = sdf_string

        future = self.spawn_client.call_async(request)

        def spawn_callback(future):
            try:
                result = future.result()

                if result.success:
                    self.active_chunks[chunk_index] = model_name

                    self.node.get_logger().info(
                        f'Spawned {model_name}'
                    )
                else:
                    self.node.get_logger().error(
                        f'Failed to spawn {model_name}: {result.status}'
                    )

            except Exception as error:
                self.node.get_logger().error(
                    f'Spawn error for {model_name}: {error}'
                )

        future.add_done_callback(spawn_callback)

        return True


    # ---------------------------------------------------------
    # Remove chunk
    # ---------------------------------------------------------

    def remove_chunk(self, row, column):
        """
        Removes a spawned grass chunk from Gazebo.
        """

        chunk_index = (row, column)

        if chunk_index not in self.active_chunks:
            return False

        model_name = self.active_chunks[chunk_index]

        request = DeleteEntity.Request()
        request.entity.name = model_name
        request.entity.type = 2  # MODEL

        future = self.delete_client.call_async(request)

        def delete_callback(future):
            try:
                result = future.result()

                if result.success:
                    self.active_chunks.pop(chunk_index, None)
                    self.node.get_logger().info(
                        f'Removed {model_name}'
                    )
                else:
                    self.node.get_logger().error(
                        f'Failed to remove {model_name}: {result.status}'
                    )

            except Exception as error:
                self.node.get_logger().error(
                    f'Delete error for {model_name}: {error}'
                )

        future.add_done_callback(delete_callback)

        return True

    # ---------------------------------------------------------
    # Determine desired chunks
    # ---------------------------------------------------------

    def get_desired_chunks(self, x, y, radius=1):
        """
        Determines which chunks should be loaded around a world position.

        Radius is measured in chunk indices.
        """

        current_chunk = self.world_to_chunk(x, y)

        if current_chunk is None:
            return set()

        center_row, center_column = current_chunk

        desired_chunks = set()

        for row in range(
            center_row - radius,
            center_row + radius + 1
        ):
            for column in range(
                center_column - radius,
                center_column + radius + 1
            ):

                if (
                    0 <= row < self.num_chunk_rows
                    and 0 <= column < self.num_chunk_columns
                ):
                    desired_chunks.add((row, column))

        return desired_chunks

    # ---------------------------------------------------------
    # Update loaded chunks
    # ---------------------------------------------------------

    def update_chunks(self, x, y, radius=1):
        """
        Updates loaded chunks based on the robot's world position.
        """

        desired_chunks = self.get_desired_chunks(
            x,
            y,
            radius
        )

        active_chunks = set(self.active_chunks.keys())

        # Spawn chunks that should be loaded but aren't
        chunks_to_spawn = desired_chunks - active_chunks

        # Remove chunks that are no longer needed
        chunks_to_remove = active_chunks - desired_chunks

        for row, column in chunks_to_spawn:
            chunk = self.get_chunk(row, column)

            if chunk is not None:
                self.spawn_chunk(chunk)

        for row, column in chunks_to_remove:
            self.remove_chunk(row, column)

    # ---------------------------------------------------------
    # Remove all chunks
    # ---------------------------------------------------------

    def remove_all_chunks(self):
        """
        Removes every currently tracked chunk from Gazebo.
        """

        for row, column in list(self.active_chunks.keys()):
            self.remove_chunk(row, column)

    def wait_for_services(self):
        self.node.get_logger().info(
            'Waiting for Gazebo spawn service...'
        )

        while not self.spawn_client.wait_for_service(timeout_sec=1.0):
            self.node.get_logger().info(
                'Waiting for spawn service...'
            )

        self.node.get_logger().info(
            'Waiting for Gazebo delete service...'
        )

        while not self.delete_client.wait_for_service(timeout_sec=1.0):
            self.node.get_logger().info(
                'Waiting for delete service...'
            )
