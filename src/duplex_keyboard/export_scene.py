"""Optional offline rebuild of the display mesh with Blender's bpy module."""
from pathlib import Path
import hashlib

import bpy
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / 'scenes/zhiyi_duplex.blend'


def export():
    bpy.ops.wm.open_mainfile(filepath=str(SOURCE), load_ui=False, use_scripts=False)
    parts = []
    depsgraph = bpy.context.evaluated_depsgraph_get()
    for obj in bpy.context.scene.objects:
        if obj.type not in ('MESH','FONT') or obj.name == 'zhiyi_foliage':
            continue
        mesh = obj.data if obj.type == 'MESH' else obj.evaluated_get(depsgraph).to_mesh()
        mesh.calc_loop_triangles()
        vertices = np.empty((len(mesh.vertices), 3), 'f')
        mesh.vertices.foreach_get('co', vertices.ravel())
        mat = np.asarray(obj.matrix_world)
        vertices = vertices @ mat[:3, :3].T + mat[:3, 3]
        idx = np.empty((len(mesh.loop_triangles), 3), 'i')
        mesh.loop_triangles.foreach_get('vertices', idx.ravel())
        tri = vertices[idx]
        ids = np.empty(len(tri), 'i')
        mesh.loop_triangles.foreach_get('material_index', ids)
        colors = []
        for material in mesh.materials:
            rgb = np.clip(material.diffuse_color[:3], 0., 1.) ** .45
            kind = {'maple': 2, 'oak': 2, 'light': 3}.get(material.name, 0)
            if obj.name == 'zhiyi_glass':
                rgb = [.38, .65, .75]
            colors.append([*rgb, kind])
        style = np.asarray(colors or [[.8, .8, .8, 0]])[ids]
        if obj.type == 'FONT':
            style[:] = [1., .99, .89, 3]
        ext = np.ptp(tri, axis=1)
        flat = (ext[:, 2] < .02) & (ext[:, 0]*ext[:, 1] > .3)
        floors = flat & (np.minimum(abs(tri[:, 0, 2]), abs(tri[:, 0, 2]-3.744)) < .02)
        style[floors] = [.77, .83, .84, 1]
        in_scene = ((tri.min(1) < [51, 27, 9]) & (tri.max(1) > [-45, -41, -2])).all(1)
        parts.append(np.column_stack((tri.reshape(-1, 9), style))[in_scene])
    data = np.vstack(parts)
    # World positions quantized to 1 mm. Display only, never a planning input.
    np.savez_compressed(Path(__file__).with_name('duplex_view.npz'),
                        xyz=np.rint(data[:, :9]*1000).astype('<i4'),
                        rgb=np.rint(data[:, 9:12]*255).astype('u1'),
                        kind=data[:, 12].astype('u1'),
                        source=hashlib.sha256(SOURCE.read_bytes()).hexdigest())
    print(len(data), 'triangles')


if __name__ == '__main__':
    export()
