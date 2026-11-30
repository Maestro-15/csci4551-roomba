import xml.etree.ElementTree as ET

def generate_chunk_sdf(chunk, model_name):
    cells = chunk["cells"]
    chunk_x = sum(cell.x for cell in cells) / len(cells)
    chunk_y = sum(cell.y for cell in cells) / len(cells)

    # Create SDF structure
    sdf = ET.Element("sdf", version="1.7")
    model = ET.SubElement(
        sdf,
        "model",
        name=model_name
    )
    ET.SubElement(model, "static").text = "true" # No collision geometry
    ET.SubElement(model, "pose").text = ( # Place model at center of chunk
        f"{chunk_x} {chunk_y} 0 0 0 0"
    )
    link = ET.SubElement(model, "link", name="grass") # one link for the chunk

    # Generate visuals for every cell
    for i, cell in enumerate(cells):

        # Convert world coordinates to local coordinates
        local_x = cell.x - chunk_x
        local_y = cell.y - chunk_y

        # Grass box dimensions
        grass_height = cell.height
        cell_size = cell.size

        # Position box on top of terrain
        local_z = cell.z + (grass_height / 2)

        # Create visual
        visual = ET.SubElement(
            link,
            "visual",
            name=f"cell_{i}"
        )

        ET.SubElement(visual, "pose").text = (
            f"{local_x} {local_y} {local_z} 0 0 0"
        )

        geometry = ET.SubElement(visual, "geometry")
        box = ET.SubElement(geometry, "box")

        ET.SubElement(box, "size").text = (
            f"{cell_size} {cell_size} {grass_height}"
        )

    # Format XML
    ET.indent(sdf, space="  ")

    return ET.tostring(sdf, encoding="unicode")
