#!/usr/bin/env python3
"""从人物参考图构建 50 × 5 × 150 mm 实体，并输出 Gazebo 模型资源。"""

import argparse
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import bmesh
import bpy
from mathutils import Vector

sys.path.insert(0, str(Path(__file__).resolve().parent))
import create_community_gardener_blend as gardener
from export_building_03_gazebo import add, collada_mesh


NAME = 'person_community_01_solid'
OUTPUT = Path(__file__).resolve().parents[1] / 'models' / NAME
SIZE = (0.05, 0.005, 0.15)


def solid_geometry():
    gardener.model()
    for obj in list(bpy.context.scene.objects):
        if obj.type == 'CURVE':
            obj.data.use_fill_caps = True
    bpy.ops.object.select_all(action='SELECT')
    bpy.ops.object.convert(target='MESH')
    objects = [obj for obj in bpy.context.scene.objects if obj.type == 'MESH']
    bpy.context.view_layer.update()
    # 先应用修改器与旋转，再按整体包围盒调整到规定的三个外形尺寸。
    for obj in objects:
        obj.data.transform(obj.matrix_world)
        obj.matrix_world.identity()
    vertices = [vertex for obj in objects for vertex in obj.data.vertices]
    low = Vector(tuple(min(vertex.co[axis] for vertex in vertices) for axis in range(3)))
    high = Vector(tuple(max(vertex.co[axis] for vertex in vertices) for axis in range(3)))
    extent = high - low
    origin = Vector(((low.x + high.x) / 2, (low.y + high.y) / 2, low.z))
    for vertex in vertices:
        vertex.co = Vector(tuple((vertex.co[i] - origin[i]) * SIZE[i] / extent[i] for i in range(3)))
    for obj in objects:
        mesh = bmesh.new()
        try:
            mesh.from_mesh(obj.data)
            # 焊接曲线转换网格后的端盖重合顶点，形成闭合实体。
            bmesh.ops.remove_doubles(mesh, verts=list(mesh.verts), dist=1e-9)
            bmesh.ops.recalc_face_normals(mesh, faces=list(mesh.faces))
            if any(not edge.is_manifold for edge in mesh.edges):
                raise ValueError('Non-manifold geometry: ' + obj.name)
            if any(face.calc_area() < 1e-18 for face in mesh.faces):
                raise ValueError('Degenerate face: ' + obj.name)
            if abs(mesh.calc_volume(signed=True)) < 1e-18:
                raise ValueError('Zero-volume geometry: ' + obj.name)
            mesh.to_mesh(obj.data)
            obj.data.update()
        finally:
            mesh.free()
    vertices = [vertex for obj in objects for vertex in obj.data.vertices]
    for axis, dimension in enumerate(SIZE):
        measured = max(v.co[axis] for v in vertices) - min(v.co[axis] for v in vertices)
        if abs(measured - dimension) > 1e-7:
            raise ValueError('Incorrect mesh dimensions')
    print('VERIFIED_SOLID dimensions_m={} closed_meshes={}'.format(SIZE, len(objects)))
    return objects


def gazebo_files(output):
    sdf = ET.Element('sdf', version='1.6')
    model = add(sdf, 'model', name=NAME)
    add(model, 'static', 'true')
    link = add(model, 'link', name='person')
    visual = add(link, 'visual', name='solid_colored_geometry')
    mesh = add(add(visual, 'geometry'), 'mesh')
    add(mesh, 'uri', 'model://{}/meshes/{}.dae'.format(NAME, NAME))
    add(mesh, 'scale', '1 1 1')
    add(visual, 'cast_shadows', 'true')
    collision = add(link, 'collision', name='person_envelope')
    add(collision, 'pose', '0 0 0.075 0 0 0')
    add(add(add(collision, 'geometry'), 'box'), 'size', '0.05 0.005 0.15')
    ET.indent(sdf)
    ET.ElementTree(sdf).write(output / 'model.sdf', encoding='utf-8', xml_declaration=True)
    config = ET.Element('model')
    add(config, 'name', NAME)
    add(config, 'version', '1.0')
    add(config, 'sdf', 'model.sdf', version='1.6')
    add(config, 'description', 'Solid stylized gardener; 0.05 x 0.005 x 0.15 m. '
        'Colored closed meshes, no image textures. Front: -Y. Hidden surfaces inferred.')
    ET.indent(config)
    ET.ElementTree(config).write(output / 'model.config', encoding='utf-8', xml_declaration=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=OUTPUT)
    parser.add_argument('--overwrite', action='store_true')
    parser.add_argument('--no-render', action='store_true')
    args = parser.parse_args(sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else [])
    if args.output.exists() and not args.overwrite:
        raise FileExistsError('Output exists; use --overwrite explicitly: ' + str(args.output))
    if not gardener.REFERENCE.is_file():
        raise FileNotFoundError(gardener.REFERENCE)
    bpy.ops.object.select_all(action='SELECT')
    bpy.ops.object.delete(use_global=False)
    scene = bpy.context.scene
    scene.unit_settings.system = 'METRIC'
    scene.unit_settings.scale_length = 1
    objects = solid_geometry()
    collection = objects[0].users_collection[0]
    collection.name = 'Community gardener - solid geometry'
    collection['dimensions_m'] = SIZE
    collection['reference'] = str(gardener.REFERENCE)
    collection['inferred_geometry'] = 'Stylized rear and hidden surfaces; flattened to requested 5 mm depth'
    (args.output / 'meshes').mkdir(parents=True, exist_ok=True)
    collada_mesh(args.output / 'meshes' / (NAME + '.dae'), objects)
    gazebo_files(args.output)
    gardener.camera_and_reference()
    scene.render.engine = 'CYCLES'
    scene.cycles.device = 'CPU'
    scene.cycles.samples = 24
    scene.render.resolution_x = 650
    scene.render.resolution_y = 1100
    scene.render.resolution_percentage = 100
    scene.world.use_nodes = True
    background = next(n for n in scene.world.node_tree.nodes if n.type == 'BACKGROUND')
    background.inputs['Color'].default_value = (0.13, 0.16, 0.19, 1)
    background.inputs['Strength'].default_value = 0.7
    bpy.ops.object.select_all(action='DESELECT')
    for obj in objects:
        obj.select_set(True)
    bpy.context.view_layer.objects.active = objects[0]
    bpy.ops.export_scene.gltf(filepath=str(args.output / (NAME + '.glb')),
        export_format='GLB', use_selection=True, export_cameras=False, export_lights=False)
    bpy.ops.file.pack_all()
    bpy.context.preferences.filepaths.save_version = 0
    scene.render.filepath = str(args.output / (NAME + '_front.png'))
    bpy.ops.wm.save_as_mainfile(filepath=str(args.output / (NAME + '.blend')))
    if not args.no_render:
        for label, position in [('front', (0.025, -0.38, 0.089)),
                                ('perspective', (0.19, -0.25, 0.095)),
                                ('side', (0.35, 0, 0.075))]:
            camera = scene.camera
            camera.location = position
            camera.rotation_euler = (Vector((0, 0, 0.075)) - camera.location).to_track_quat('-Z', 'Y').to_euler()
            scene.render.filepath = str(args.output / (NAME + '_' + label + '.png'))
            bpy.ops.render.render(write_still=True)
    print('GAZEBO_MODEL ' + str(args.output))


if __name__ == '__main__':
    main()
