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
