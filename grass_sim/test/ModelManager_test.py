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

# Select chunks
chunks = [
    chunk_grid[2][2],
    chunk_grid[2][3],
    chunk_grid[3][2],
    chunk_grid[3][3]
]

model_manager.spawn_chunks(chunks)
import time
time.sleep(5)
model_manager.delete_chunks(chunks)
time.sleep(5)

#Remove node and shutdown ros2
model_manager.destroy_node()
rclpy.shutdown()