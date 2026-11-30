import rclpy
from rclpy.node import Node
from pathlib import Path

from grass_sim.config_loader import load_config, load_heightmap
from grass_sim.grass_grid import generate_cell_grid, generate_chunks
from grass_sim.grass_cell import convert_cell_grid
from grass_sim.model_manager import ModelManager


class GrassSimulationNode(Node):
    
    def __init__(self):
        super().__init__('grass_simulation')

        # Load configuration and heightmap
        config = load_config()
        heightmap = load_heightmap(config)

        # Generate grids
        cell_grid = generate_cell_grid(config, heightmap)
        grass_grid = convert_cell_grid(cell_grid, config)
        chunk_grid = generate_chunks(grass_grid, config)

        self.get_logger().info(
            f'Generated {len(cell_grid) * len(cell_grid[0])} grass cells'
        )
        self.get_logger().info(
            f'Generated {len(chunk_grid)} grass chunks'
        )

        # Generated SDF directory
        output_dir = (
            Path(__file__).resolve().parents[1] / "generated_sdf"
        )

        # Initialize model manager
        self.manager = ModelManager(
            node=self,
            config=config,
            chunk_grid=chunk_grid,
            world_name="lawn_world",
            output_dir=output_dir
        )
        self.manager.wait_for_services()
        self.manager.spawn_chunk(chunk_grid[0])
        # Spawn first chunk
        self.manager.spawn_chunk(chunk_grid[0])


def main(args=None):
    rclpy.init(args=args)

    node = GrassSimulationNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
