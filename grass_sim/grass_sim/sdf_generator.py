import xml.etree.ElementTree as ET
from pathlib import Path

# Shared texture scale for both chunk representations
TEXTURE_SIZE = 2.0

# Calculates individual cell mesh geometry
def write_cell_obj(mesh, cell, vertex_offset=0, uv_offset=0, normal_offset=0):
    # Calculations for cell dimentions
    h = cell.size / 2
    x0, x1 = cell.x - h, cell.x + h
    y0, y1 = cell.y - h, cell.y + h
    z0, z1 = cell.z, cell.z + cell.height

    vertices = [
        (x0, y0, z0), (x1, y0, z0),
        (x1, y1, z0), (x0, y1, z0),
        (x0, y0, z1), (x1, y0, z1),
        (x1, y1, z1), (x0, y1, z1)
    ]

    for x, y, z in vertices:
        mesh.write(f'v {x} {y} {z}\n')

    # Face vertex indices, normals, and texture coordinate mappings
    faces = [
        ((0, 2, 1, 3), (0, 0, -1), 'xy'),
        ((4, 5, 6, 7), (0, 0, 1), 'xy'),
        ((0, 1, 5, 4), (0, -1, 0), 'xz'),
        ((2, 3, 7, 6), (0, 1, 0), 'xz'),
        ((1, 2, 6, 5), (1, 0, 0), 'yz'),
        ((3, 0, 4, 7), (-1, 0, 0), 'yz')
    ]
    # Creates cell normals for each face
    for indices, normal, mapping in faces:
        mesh.write(f'vn {normal[0]} {normal[1]} {normal[2]}\n')
        # Write texture coordinates using world coordinates
        for i in indices:
            x, y, z = vertices[i]
            if mapping == 'xy':
                u, v = x / TEXTURE_SIZE, y / TEXTURE_SIZE
            elif mapping == 'xz':
                u, v = x / TEXTURE_SIZE, z / TEXTURE_SIZE
            else:
                u, v = y / TEXTURE_SIZE, z / TEXTURE_SIZE
            mesh.write(f'vt {u} {v}\n')
        # Split face into two triangles
        for triangle in ((0, 1, 2), (0, 2, 3)):
            face = [
                f'{vertex_offset + indices[i] + 1}/'
                f'{uv_offset + i + 1}/'
                f'{normal_offset + 1}'
                for i in triangle
            ]
            mesh.write('f ' + ' '.join(face) + '\n')
        uv_offset += 4
        normal_offset += 1
    return vertex_offset + 8, uv_offset, normal_offset

# Generates mesh for one cell
def generate_cell_mesh(cell, mesh_path):
    mesh_path = Path(mesh_path)
    mesh_path.parent.mkdir(parents=True, exist_ok=True)
    with open(mesh_path, 'w') as mesh:
        write_cell_obj(mesh, cell)
    return mesh_path

# Combines all grass cells into one chunk mesh
def generate_chunk_mesh(chunk, mesh_path):

    # Set mesh generation directory
    mesh_path = Path(mesh_path)
    mesh_path.parent.mkdir(parents=True, exist_ok=True)

    vertex_offset = 0
    uv_offset = 0
    normal_offset = 0
    # creates whole chunk mesh
    with open(mesh_path, 'w') as mesh:
        for cell in chunk.cells:
            vertex_offset, uv_offset, normal_offset = write_cell_obj(
                mesh,
                cell,
                vertex_offset,
                uv_offset,
                normal_offset
            )
    return mesh_path


# Generates Chunk as one mesh object (Inactive Chunk)
def gen_mesh_chunk_sdf(chunk, mesh_path, diffuse_path):
    # Main SDF details
    sdf = ET.Element('sdf', version='1.9')
    model = ET.SubElement(sdf, 'model', name=chunk.model_name)
    ET.SubElement(model, 'static').text = 'true'
    link = ET.SubElement(model, 'link', name='body')

    # Creates visual with mesh
    visual = ET.SubElement(link, 'visual', name='grass_mesh')
    geometry = ET.SubElement(visual, 'geometry')
    mesh = ET.SubElement(geometry, 'mesh')
    ET.SubElement(mesh, 'uri').text = str(Path(mesh_path).resolve())

    # Creates material
    material = ET.SubElement(visual, 'material')
    ET.SubElement(material, 'ambient').text = '1 1 1 1'
    ET.SubElement(material, 'diffuse').text = '1 1 1 1'
    ET.SubElement(material, 'specular').text = '1 1 1 1'

    # Assigns grass texture
    pbr = ET.SubElement(material, 'pbr')
    metal = ET.SubElement(pbr, 'metal')
    ET.SubElement(metal, 'albedo_map').text = str(Path(diffuse_path).resolve())
    ET.SubElement(metal, 'roughness').text = '0.8'
    return sdf

# Generates a chunk with individual cell visuals (Active Chunk)
def gen_element_chunk_sdf(chunk, diffuse_path, mesh_dir):
    # Main SDF details
    sdf = ET.Element('sdf', version='1.9')
    model = ET.SubElement(sdf, 'model', name=chunk.model_name)
    ET.SubElement(model, 'static').text = 'true'
    link = ET.SubElement(model, 'link', name='body')
    ET.SubElement(link, 'pose').text = '0 0 0 0 0 0'

    # Create directory for individual cell meshes
    mesh_dir = Path(mesh_dir) / f'{chunk.model_name}_cells'
    mesh_dir.mkdir(parents=True, exist_ok=True)

    for cell in chunk.cells:
        # Generate individual cell mesh
        cell_mesh = generate_cell_mesh(
            cell,
            mesh_dir / f'cell_{cell.row}_{cell.column}.obj'
        )
        visual = ET.SubElement(
            link,
            'visual',
            name=f'cell_{cell.row}_{cell.column}'
        )
        # Define Elements
        ET.SubElement(visual, 'pose').text = '0 0 0 0 0 0'
        geometry = ET.SubElement(visual, 'geometry')
        mesh = ET.SubElement(geometry, 'mesh')
        ET.SubElement(mesh, 'uri').text = str(cell_mesh.resolve())

        # Grass material
        material = ET.SubElement(visual, 'material')
        ET.SubElement(material, 'ambient').text = '1 1 1 1'
        ET.SubElement(material, 'diffuse').text = '1 1 1 1'
        ET.SubElement(material, 'specular').text = '1 1 1 1'
        pbr = ET.SubElement(material, 'pbr')
        metal = ET.SubElement(pbr, 'metal')
        ET.SubElement(metal, 'albedo_map').text = str(Path(diffuse_path).resolve())
        ET.SubElement(metal, 'roughness').text = '0.8'
    return sdf
