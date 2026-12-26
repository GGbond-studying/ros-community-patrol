#!/usr/bin/env python3
"""参照电动车照片生成实体模型，外观使用几何和材质而非整张图片贴图。"""

import argparse
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import bpy
import bmesh
from mathutils import Vector

sys.path.insert(0, str(Path(__file__).resolve().parent))
from export_building_03_gazebo import add, collada_mesh


ROOT = Path(__file__).resolve().parents[3]
REFERENCE = ROOT / "场地物料" / "实物图" / "电动车.jpg"
NAME = "electric_vehicle_3d"
OUTPUT = ROOT / "src" / "robot_simulation" / "models" / NAME
TARGET = (0.14, 0.05, 0.10)  # 尺寸轴依次为长度 X、宽度 Y、高度 Z，单位与人物场景一致。


def material(name, color, roughness=0.65, metallic=0.0):
    mat = bpy.data.materials.new(name)
    mat.diffuse_color = (*color, 1.0)
    mat.use_nodes = True
    shader = next(node for node in mat.node_tree.nodes if node.type == "BSDF_PRINCIPLED")
    shader.inputs["Base Color"].default_value = (*color, 1.0)
    shader.inputs["Roughness"].default_value = roughness
    shader.inputs["Metallic"].default_value = metallic
    return mat


def finish(obj, name, mat, collection, bevel=0.0007):
    obj.name = name
    obj.data.name = name
    obj.data.materials.append(mat)
    for owner in list(obj.users_collection):
        owner.objects.unlink(obj)
    collection.objects.link(obj)
    if bevel:
        modifier = obj.modifiers.new("Soft molded edges", "BEVEL")
        modifier.width = bevel
        modifier.segments = 2
        modifier.limit_method = "ANGLE"
        obj.modifiers.new("Weighted corner normals", "WEIGHTED_NORMAL")
    return obj


def box(name, location, size, mat, collection, bevel=0.0007, rotation=None):
    bpy.ops.mesh.primitive_cube_add(size=1, location=location)
    obj = bpy.context.object
    obj.dimensions = size
    if rotation:
        obj.rotation_euler = rotation
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    return finish(obj, name, mat, collection, bevel)


def cylinder(name, location, radius, depth, mat, collection, rotation=(math.pi / 2, 0, 0), vertices=32, bevel=0.0004):
    bpy.ops.mesh.primitive_cylinder_add(vertices=vertices, radius=radius, depth=depth,
                                        location=location, rotation=rotation)
    return finish(bpy.context.object, name, mat, collection, bevel)


def sphere(name, location, scale, mat, collection):
    bpy.ops.mesh.primitive_uv_sphere_add(segments=24, ring_count=12, location=location)
    obj = bpy.context.object
    obj.scale = scale
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    return finish(obj, name, mat, collection, 0.0)


def torus(name, location, major, minor, mat, collection):
    bpy.ops.mesh.primitive_torus_add(major_radius=major, minor_radius=minor,
                                     major_segments=32, minor_segments=10,
                                     location=location, rotation=(math.pi / 2, 0, 0))
    return finish(bpy.context.object, name, mat, collection, 0.00025)


def rod_between(name, start, end, radius, mat, collection):
    start, end = Vector(start), Vector(end)
    direction = end - start
    obj = cylinder(name, (start + end) / 2, radius, direction.length, mat, collection,
                   rotation=(0, 0, 0), vertices=16, bevel=radius * 0.25)
    obj.rotation_mode = "QUATERNION"
    obj.rotation_quaternion = direction.to_track_quat("Z", "Y")
    return obj


def wheel(name, x, z, tire, hub, black, collection):
    # 轮轴沿 Y 排列，车轮的圆面位于车辆左右两侧。
    torus(name + " tire", (x, 0, z), tire * 0.70, tire * 0.22, black, collection)
    cylinder(name + " hub", (x, 0, z), tire * 0.36, 0.010, hub, collection, vertices=24)
    cylinder(name + " axle", (x, 0, z), tire * 0.10, 0.014, black, collection, vertices=16)
    for side in (-1, 1):
        for angle in range(0, 360, 45):
            rad = math.radians(angle)
            rod_between(name + " spoke", (x, side * 0.006, z),
                        (x + math.cos(rad) * tire * 0.52, side * 0.006, z + math.sin(rad) * tire * 0.52),
                        tire * 0.035, hub, collection)


def build_geometry():
    collection = bpy.data.collections.new("Electric vehicle - inferred solid geometry")
    bpy.context.scene.collection.children.link(collection)
    black = material("Rubber and black trim", (0.025, 0.035, 0.034), 0.86)
    dark = material("Dark frame", (0.045, 0.070, 0.068), 0.62, 0.15)
    teal = material("Turquoise body panels", (0.03, 0.70, 0.58), 0.38)
    white = material("Ivory body panels", (0.82, 0.88, 0.84), 0.48)
    seat_mat = material("Seat", (0.035, 0.045, 0.043), 0.72)
    silver = material("Metal details", (0.35, 0.42, 0.39), 0.34, 0.65)
    red = material("Rear reflector", (0.72, 0.035, 0.025), 0.38)

    # 按参考外观建立两轮及轮毂部件。
    wheel("Front wheel", -0.052, 0.017, 0.017, dark, black, collection)
    wheel("Rear wheel", 0.052, 0.017, 0.017, dark, black, collection)
    # 构建踏板、电池区域和上部白色车壳。
    box("Lower battery case", (0.006, 0, 0.030), (0.074, 0.034, 0.021), dark, collection, 0.0022)
    box("Footboard", (0.006, 0, 0.043), (0.084, 0.036, 0.010), black, collection, 0.0018)
    box("White side fairing", (0.010, -0.019, 0.057), (0.071, 0.006, 0.027), white, collection, 0.0018)
    box("Turquoise side panel", (0.004, -0.023, 0.062), (0.050, 0.004, 0.022), teal, collection, 0.0012)
    box("Battery top", (0.000, 0, 0.060), (0.060, 0.028, 0.012), white, collection, 0.0020)
    # 添加座垫、支架及两处挡泥板。
    box("Seat support", (0.036, 0, 0.069), (0.010, 0.014, 0.026), dark, collection, 0.0012)
    box("Seat", (0.038, 0, 0.084), (0.034, 0.028, 0.010), seat_mat, collection, 0.0040)
    box("Rear fender", (0.053, 0, 0.034), (0.033, 0.042, 0.009), teal, collection, 0.0035,
        rotation=(0, math.radians(-7), 0))
    box("Front fender", (-0.054, 0, 0.036), (0.035, 0.042, 0.008), teal, collection, 0.0035,
        rotation=(0, math.radians(8), 0))
    box("Rear reflector", (0.068, -0.021, 0.047), (0.006, 0.003, 0.009), red, collection, 0.0008)
    # 组装前叉、转向部件、把手和灯罩。
    rod_between("Front fork left", (-0.052, -0.010, 0.027), (-0.040, -0.010, 0.076), 0.0022, dark, collection)
    rod_between("Front fork right", (-0.052, 0.010, 0.027), (-0.040, 0.010, 0.076), 0.0022, dark, collection)
    rod_between("Steering column", (-0.040, 0, 0.070), (-0.030, 0, 0.094), 0.0025, dark, collection)
    rod_between("Handlebar", (-0.035, -0.018, 0.094), (-0.035, 0.018, 0.094), 0.0022, black, collection)
    sphere("Head lamp", (-0.032, -0.020, 0.085), (0.006, 0.003, 0.006), white, collection)
    sphere("Handlebar grip left", (-0.035, -0.020, 0.094), (0.004, 0.004, 0.003), black, collection)
    sphere("Handlebar grip right", (-0.035, 0.020, 0.094), (0.004, 0.004, 0.003), black, collection)
    # 补充脚踏与支撑件等车架附件。
    rod_between("Center frame", (-0.020, 0, 0.044), (0.038, 0, 0.068), 0.0025, silver, collection)
    rod_between("Kickstand", (0.018, 0.010, 0.028), (0.008, 0.010, 0.005), 0.0015, silver, collection)
    box("Left foot peg", (0.000, -0.025, 0.051), (0.018, 0.006, 0.007), black, collection, 0.0012)
    box("Right foot peg", (0.000, 0.025, 0.051), (0.018, 0.006, 0.007), black, collection, 0.0012)
    root = bpy.data.objects.new("Electric vehicle dimensions", None)
    collection.objects.link(root)
    root["length_m"], root["width_m"], root["height_m"] = TARGET
    root["reference"] = str(REFERENCE.relative_to(ROOT))
    root["inferred_geometry"] = "Rear surfaces and hidden frame details inferred from the single photograph"
    for obj in collection.objects:
        if obj.type == "MESH":
            obj.parent = root
    return collection, root


def normalize_meshes(objects):
    bpy.context.view_layer.update()
    for obj in objects:
        bpy.context.view_layer.objects.active = obj
        obj.select_set(True)
        bpy.ops.object.convert(target="MESH")
        obj.select_set(False)
    for obj in objects:
        obj.data.transform(obj.matrix_world)
        obj.matrix_world.identity()
    vertices = [v for obj in objects for v in obj.data.vertices]
    low = Vector(tuple(min(v.co[i] for v in vertices) for i in range(3)))
    high = Vector(tuple(max(v.co[i] for v in vertices) for i in range(3)))
    extent = high - low
    origin = Vector(((low.x + high.x) / 2, (low.y + high.y) / 2, low.z))
    for obj in objects:
        for vertex in obj.data.vertices:
            vertex.co = Vector(tuple((vertex.co[i] - origin[i]) * TARGET[i] / extent[i] for i in range(3)))
        mesh = bmesh.new()
        try:
            mesh.from_mesh(obj.data)
            bmesh.ops.remove_doubles(mesh, verts=list(mesh.verts), dist=1e-9)
            bmesh.ops.recalc_face_normals(mesh, faces=list(mesh.faces))
            if any(not edge.is_manifold for edge in mesh.edges):
                raise ValueError("Non-manifold geometry: " + obj.name)
            mesh.to_mesh(obj.data)
            obj.data.update()
        finally:
            mesh.free()
    vertices = [v for obj in objects for v in obj.data.vertices]
    actual = tuple(max(v.co[i] for v in vertices) - min(v.co[i] for v in vertices) for i in range(3))
    if any(abs(a - t) > 1e-7 for a, t in zip(actual, TARGET)):
        raise ValueError("Incorrect mesh dimensions: {}".format(actual))
    print("VERIFIED_SOLID dimensions_m={} closed_meshes={}".format(TARGET, len(objects)))


def setup_scene(scene):
    studio = bpy.data.collections.new("Studio - excluded from export")
    scene.collection.children.link(studio)
    backdrop = material("Studio backdrop", (0.06, 0.075, 0.08), 0.9)
    box("Studio floor", (0, 0, -0.001), (1.0, 1.0, 0.002), backdrop, studio, 0)
    bpy.ops.object.camera_add(location=(-0.22, -0.24, 0.16))
    camera = bpy.context.object
    camera.rotation_euler = (Vector((0, 0, 0.045)) - camera.location).to_track_quat("-Z", "Y").to_euler()
    camera.data.type = "ORTHO"
    camera.data.ortho_scale = 0.18
    scene.camera = camera
    for owner in list(camera.users_collection):
        owner.objects.unlink(camera)
    studio.objects.link(camera)
    for location, energy in (((-0.20, -0.25, 0.28), 22), ((0.22, -0.08, 0.18), 12), ((0.0, 0.20, 0.24), 15)):
        bpy.ops.object.light_add(type="AREA", location=location)
        light = bpy.context.object
        light.data.energy = energy
        light.data.size = 0.18
        light.rotation_euler = (Vector((0, 0, 0.04)) - light.location).to_track_quat("-Z", "Y").to_euler()
        for owner in list(light.users_collection):
            owner.objects.unlink(light)
        studio.objects.link(light)
    scene.world.use_nodes = True
    scene.world.node_tree.nodes["Background"].inputs["Color"].default_value = (0.035, 0.045, 0.05, 1)
    scene.world.node_tree.nodes["Background"].inputs["Strength"].default_value = 0.45
    # 按 Blender 当前版本选择支持的 Eevee 引擎名称。
    scene.render.engine = "BLENDER_EEVEE_NEXT" if "BLENDER_EEVEE_NEXT" in {
        item.identifier for item in bpy.types.RenderSettings.bl_rna.properties["engine"].enum_items
    } else "BLENDER_EEVEE"
    scene.render.resolution_x, scene.render.resolution_y = 900, 650
    scene.render.resolution_percentage = 100


def gazebo_files(output):
    sdf = ET.Element("sdf", version="1.6")
    model = add(sdf, "model", name=NAME)
    add(model, "static", "true")
    link = add(model, "link", name="body")
    visual = add(link, "visual", name="solid_colored_geometry")
    mesh = add(add(visual, "geometry"), "mesh")
    add(mesh, "uri", "model://{}/meshes/{}.dae".format(NAME, NAME))
    add(mesh, "scale", "1 1 1")
    add(visual, "cast_shadows", "true")
    for name, pose, size in (
        ("body", (0.006, 0, 0.045), (0.090, 0.040, 0.055)),
        ("front_wheel", (-0.052, 0, 0.017), (0.034, 0.040, 0.034)),
        ("rear_wheel", (0.052, 0, 0.017), (0.034, 0.040, 0.034)),
        ("handlebar", (-0.035, 0, 0.088), (0.010, 0.045, 0.012)),
    ):
        collision = add(link, "collision", name=name)
        add(collision, "pose", "{} {} {} 0 0 0".format(*pose))
        add(add(add(collision, "geometry"), "box"), "size", "{} {} {}".format(*size))
    ET.indent(sdf)
    ET.ElementTree(sdf).write(output / "model.sdf", encoding="utf-8", xml_declaration=True)
    config = ET.Element("model")
    add(config, "name", NAME)
    add(config, "version", "1.0")
    add(config, "sdf", "model.sdf", version="1.6")
    add(config, "description", "Solid stylized electric scooter inferred from 电动车.jpg; 0.14 x 0.05 x 0.10 m, no image textures.")
    ET.indent(config)
    ET.ElementTree(config).write(output / "model.config", encoding="utf-8", xml_declaration=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=OUTPUT)
    parser.add_argument("--overwrite", action="store_true")
    parser.add_argument("--no-render", action="store_true")
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else [])
    if args.output.exists() and not args.overwrite:
        raise FileExistsError("Output exists; use --overwrite explicitly: " + str(args.output))
    if not REFERENCE.is_file():
        raise FileNotFoundError(REFERENCE)
    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.object.delete(use_global=False)
    scene = bpy.context.scene
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.scale_length = 1
    collection, _ = build_geometry()
    objects = [obj for obj in collection.objects if obj.type == "MESH"]
    normalize_meshes(objects)
    (args.output / "meshes").mkdir(parents=True, exist_ok=True)
    collada_mesh(args.output / "meshes" / (NAME + ".dae"), objects)
    gazebo_files(args.output)
    setup_scene(scene)
    bpy.ops.object.select_all(action="DESELECT")
    for obj in objects:
        obj.select_set(True)
    bpy.context.view_layer.objects.active = objects[0]
    bpy.ops.export_scene.gltf(filepath=str(args.output / (NAME + ".glb")), export_format="GLB",
                              use_selection=True, export_cameras=False, export_lights=False)
    bpy.ops.wm.save_as_mainfile(filepath=str(args.output / (NAME + ".blend")))
    if not args.no_render:
        scene.render.filepath = str(args.output / (NAME + "_perspective.png"))
        bpy.ops.render.render(write_still=True)
    print("GAZEBO_MODEL " + str(args.output))


if __name__ == "__main__":
    main()
