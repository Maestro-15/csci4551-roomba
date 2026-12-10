import rclpy
import time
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

all_chunks = [
    chunk
    for row in chunk_grid
    for chunk in row
    if chunk is not None
]

model_manager.spawn_chunks(all_chunks, representation="mesh")

# Remove node and shutdown ROS 2
model_manager.destroy_node()
rclpy.shutdown()