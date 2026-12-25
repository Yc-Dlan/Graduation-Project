"""Sample the surface heights in the Baylands Fuel mesh for Gazebo overlays."""

from xml.etree import ElementTree as ET

import numpy as np


SURFACES = {
    'Road-lib', 'Asphalt-lib', 'Sidewalk-lib', 'Concrete-lib', 'ConcreteGround_01-lib',
    'ConcreteGround_02-lib', 'ConcretePebbled-lib', 'DirtPath-lib',
}


class BaylandsTerrain:
    def __init__(self, mesh_path, offset):
        root = ET.parse(mesh_path).getroot()
        ns = root.tag.split('}')[0] + '}'
        meshes = {element.attrib['id']: element.find(f'{ns}mesh')
                  for element in root.iter(f'{ns}geometry') if element.attrib['id'] in SURFACES}
        triangles = []
        for node in root.iter(f'{ns}node'):
            instance = node.find(f'{ns}instance_geometry')
            mesh = meshes.get(instance.attrib['url'][1:]) if instance is not None else None
            if mesh is None:
                continue
            matrix = np.fromstring(node.findtext(f'{ns}matrix'), sep=' ').reshape(4, 4)
            source = mesh.find(f'{ns}vertices/{ns}input[@semantic="POSITION"]').attrib['source'][1:]
            vertices = np.fromstring(
                mesh.findtext(f'{ns}source[@id="{source}"]/{ns}float_array'), sep=' ',
            ).reshape(-1, 3)
            vertices = vertices @ matrix[:3, :3].T + matrix[:3, 3] + offset
            for group in mesh.findall(f'{ns}triangles'):
                inputs = group.findall(f'{ns}input')
                stride = max(int(item.attrib['offset']) for item in inputs) + 1
                column = next(int(item.attrib['offset']) for item in inputs
                              if item.attrib['semantic'] == 'VERTEX')
                indices = np.fromstring(group.findtext(f'{ns}p'), sep=' ', dtype=int)
                triangles.append(vertices[indices.reshape(-1, stride)[:, column].reshape(-1, 3)])
        xyz = np.concatenate(triangles)
        u = xyz[:, 1] - xyz[:, 0]
        v = xyz[:, 2] - xyz[:, 0]
        det = u[:, 0] * v[:, 1] - u[:, 1] * v[:, 0]
        keep = np.abs(det) > 1e-8
        self.origin, self.u, self.v, self.det = xyz[keep, 0], u[keep], v[keep], det[keep]

    def height(self, xy):
        dx, dy = (np.asarray(xy) - self.origin[:, :2]).T
        a = (dx * self.v[:, 1] - dy * self.v[:, 0]) / self.det
        b = (dy * self.u[:, 0] - dx * self.u[:, 1]) / self.det
        # The map polygons use rounded coordinates, allowing a small difference at shared edges.
        inside = (a >= -0.002) & (b >= -0.002) & (a + b <= 1.002)
        z = self.origin[inside, 2] + a[inside] * self.u[inside, 2] + b[inside] * self.v[inside, 2]
        if len(z):
            return float(z.max())
        # A point in a clipped numerical seam can fall just outside every triangle.
        closest = np.argmin(dx**2 + dy**2)
        return float(self.origin[closest, 2])
