import rclpy
from grass_sim.config_loader import load_config, load_heightmap
from grass_sim.grass_grid import generate_cell_grid, generate_chunk_grid
from grass_sim.model_manager import ModelManagerNode 

# Initiallize ros2 and create model manager node
rclpy.init()
model_manager = ModelManagerNode()

# Load configuration and heightmap
config = load_config()
heightmap = load_heightmap(config)

# Generate grids
cell_grid = generate_cell_grid(config, heightmap)
chunk_grid = generate_chunk_grid(cell_grid, config)

# Select chunk
chunk_row = 3
chunk_column = 2
chunk = chunk_grid[chunk_row][chunk_column]


# Single chunk test
model_manager.spawn_chunk(chunk, representation="mesh")

# Remove node and shutdown ROS 2
model_manager.destroy_node()
rclpy.shutdown()