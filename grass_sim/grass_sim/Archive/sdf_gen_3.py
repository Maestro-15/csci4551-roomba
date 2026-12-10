import xml.etree.ElementTree as ET
from pathlib import Path
from grass_sim.grass_cell import GrassChunk

# generates the sdf file for a single chunk containing all grass cells within it
def generate_chunk_sdf(chunk):

    sdf = ET.Element("sdf", version="1.9")
    model = ET.SubElement(sdf, "model", name=f"grass_chunk_{chunk.row}_{chunk.column}")
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", name="body")
    ET.SubElement(link, "pose").text = "0 0 0 0 0 0" # Chunk link origin matches world origin

    for cell in chunk.cells:
        visual = ET.SubElement(link, "visual", name=f"cell_{cell.row}_{cell.column}")
        
        # Box geometry for each cell - this will be replaced by grass models
        cell_z = cell.z + (cell.height/2) # Necessary to place box at the right height
        ET.SubElement(visual, "pose").text = (f"{cell.x} {cell.y} {cell_z} 0 0 0")
        geometry = ET.SubElement(visual, "geometry")
        box = ET.SubElement(geometry, "box")
        ET.SubElement(box, "size").text = (f"{cell.size} {cell.size} {cell.height}")

        # Grass material
        material = ET.SubElement(visual, "material")
        ET.SubElement(material, "ambient").text = "0.08 0.25 0.06 1"
        ET.SubElement(material, "diffuse").text = "0.08 0.25 0.06 1"
        ET.SubElement(material, "specular").text = "0.02 0.02 0.02 1"
    return sdf
