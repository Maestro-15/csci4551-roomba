import xml.etree.ElementTree as ET
from pathlib import Path

# generates a chunk .sdf file made up of all cells in given chunk 
def generate_chunk_sdf(chunk, output_dir):
    chunk_row = chunk['row']
    chunk_column = chunk['column']
    model_name = f"grass_chunk_{chunk_row}_{chunk_column}"

    # .sdf structure
    sdf = ET.Element('sdf', version='1.9')
    model = ET.SubElement(sdf, 'model', name=model_name)
    ET.SubElement(model, 'static').text = 'true'
    link = ET.SubElement(model, 'link', name='grass_cells')

    # Makes all cells in chunk a visual element
    for cell in chunk['cells']:
        visual = ET.SubElement(
            link,
            'visual',
            name=f"cell_{cell.row}_{cell.column}"
        )

    # Position at the center of the cell
    z_position = cell.z + (cell.height / 2.0)
    pose = ET.SubElement(visual, 'pose')
    pose.text = (
        f"{cell.x} {cell.y} {z_position} "
        "0 0 0"
    )

    geometry = ET.SubElement(visual, 'geometry')
    box = ET.SubElement(geometry, 'box')

    size = ET.SubElement(box, 'size')
    size.text = (
        f"{cell.size} {cell.size} {cell.height}"
    )

    material = ET.SubElement(visual, 'material')
    ET.SubElement(material, 'ambient').text = (
        "0.1 0.5 0.1 1"
    )
    ET.SubElement(material, 'diffuse').text = (
        "0.1 0.7 0.1 1"
    )

    # Write SDF file
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)

    sdf_path = output_dir / f"{model_name}.sdf"

    tree = ET.ElementTree(sdf)
    ET.indent(tree, space="  ")
    tree.write(sdf_path, encoding="utf-8", xml_declaration=True)

    return sdf_path