from pathlib import Path
import xml.etree.ElementTree as ET

from grass_sim.config_loader import load_config, load_heightmap
from grass_sim.grass_grid import generate_cell_grid, generate_chunk_grid
from grass_sim.sdf_generator import generate_chunk_sdf

def main():
    config = load_config()
    heightmap = load_heightmap(config)
    cell_grid = generate_cell_grid(config, heightmap)
    chunk_grid = generate_chunk_grid(cell_grid, config)


