#!/usr/bin/env python3
"""根据建筑 3 的参考外观生成按米计量的 U 形建筑。"""

import argparse
import math
from pathlib import Path
import sys

import bpy
from mathutils import Vector


ROOT = Path(__file__).resolve().parents[3]
REFERENCE = ROOT / "场地物料" / "实物图" / "楼3.jpg"
OUTPUT = ROOT / "src" / "robot_simulation" / "models" / "building_03_3d"
NAME = "building_03_3d"
FLOOR_BOUNDS = (0.0, 0.16, 0.32, 0.48, 0.64, 0.82, 1.0)


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--height", type=float, default=0.60)
    parser.add_argument("--width", type=float, default=0.52)
    parser.add_argument("--depth", type=float, default=0.40)
    parser.add_argument("--output", type=Path, default=OUTPUT)
    parser.add_argument("--samples", type=int, default=32)
    parser.add_argument("--no-render", action="store_true")
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else [])
    for name in ("height", "width", "depth"):
        value = getattr(args, name)
        if not math.isfinite(value) or value <= 0:
            parser.error("{} must be a finite positive number".format(name))
    if args.samples < 1:
        parser.error("samples must be positive")
    return args


def material(name, color, roughness=0.8):
    mat = bpy.data.materials.new(name)
    mat.diffuse_color = (*color, 1)
    mat.use_nodes = True
    shader = next(node for node in mat.node_tree.nodes if node.type == "BSDF_PRINCIPLED")
    shader.inputs["Base Color"].default_value = (*color, 1)
    shader.inputs["Roughness"].default_value = roughness
    return mat


def finish(obj, name, mat, collection, bevel):
    obj.name = name
    obj.data.name = name
    obj.data.materials.append(mat)
    for owner in list(obj.users_collection):
        owner.objects.unlink(obj)
    collection.objects.link(obj)
    if bevel:
        modifier = obj.modifiers.new("Fine panel edges", "BEVEL")
        modifier.width = bevel
        modifier.segments = 2
        modifier.limit_method = "ANGLE"
        obj.modifiers.new("Panel normals", "WEIGHTED_NORMAL")
    return obj


def box(name, center, size, mat, collection, bevel):
    bpy.ops.mesh.primitive_cube_add(size=1, location=center)
    obj = bpy.context.object
    obj.dimensions = size
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    return finish(obj, name, mat, collection, bevel)


def perforated_panel(name, extent, holes, thickness, transform, mat, collection, bevel):
    left, right, bottom, top = extent
    clipped = [(max(left, x0), min(right, x1), max(bottom, z0), min(top, z1))
               for x0, x1, z0, z1 in holes
               if x1 > left and x0 < right and z1 > bottom and z0 < top]
    xs = sorted({left, right} | {x for rect in clipped for x in rect[:2]})
    zs = sorted({bottom, top} | {z for rect in clipped for z in rect[2:]})
    solid = set()
    for i in range(len(xs) - 1):
        for j in range(len(zs) - 1):
            x, z = (xs[i] + xs[i + 1]) / 2, (zs[j] + zs[j + 1]) / 2
            if not any(x0 < x < x1 and z0 < z < z1 for x0, x1, z0, z1 in clipped):
                solid.add((i, j))
    vertices, faces, indices = [], [], {}

    def vertex(i, j, side):
        key = (i, j, side)
        if key not in indices:
            indices[key] = len(vertices)
            vertices.append(transform(xs[i], thickness * side / 2, zs[j]))
        return indices[key]

    for i, j in sorted(solid):
        corners = ((i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1))
        front = [vertex(x, z, -1) for x, z in corners]
        back = [vertex(x, z, 1) for x, z in corners]
        faces.extend((tuple(front), tuple(reversed(back))))
        for edge, neighbor in enumerate(((i, j - 1), (i + 1, j), (i, j + 1), (i - 1, j))):
            if neighbor not in solid:
                following = (edge + 1) % 4
                faces.append((front[following], front[edge], back[edge], back[following]))
    data = bpy.data.meshes.new(name)
    data.from_pydata(vertices, [], faces)
    data.update()
    obj = bpy.data.objects.new(name, data)
    collection.objects.link(obj)
    return finish(obj, name, mat, collection, bevel)


def window_panes(left, right, bottom, top, bar):
    middle = (left + right) / 2
    transom = bottom + (top - bottom) * 0.68
    return [
        (left, right, transom + bar / 2, top),
        (left, middle - bar / 2, bottom, transom - bar / 2),
        (middle + bar / 2, right, bottom, transom - bar / 2),
    ]


def floor_holes(count, start, end, window_width, window_gap, bottom_pad, top_pad):
    holes = []
    step = (end - start - (count - 1) * window_gap) / count
    for index in range(count):
        left = start + index * (step + window_gap)
        right = left + step
        holes.extend(window_panes(left, right, bottom_pad, top_pad, window_gap * 0.35))
    return holes


def building_holes():
    back, wings = [], []
    for floor, (bottom, top) in enumerate(zip(FLOOR_BOUNDS, FLOOR_BOUNDS[1:])):
        span = top - bottom
        z0, z1 = bottom + span * 0.23, top - span * 0.20
        if floor == 0:
            z0 = bottom + span * 0.18
        back.extend(floor_holes(6, 0.10, 0.90, 0.11, 0.018, z0, z1))
        wings.extend(floor_holes(3, 0.14, 0.86, 0.18, 0.045, z0, z1))
    return back, wings


def aim(obj, target):
    obj.rotation_euler = (Vector(target) - obj.location).to_track_quat("-Z", "Y").to_euler()


def build_model(args):
    collection = bpy.data.collections.new("Building 03 - editable shell")
    bpy.context.scene.collection.children.link(collection)
    shell = material("White satin model board", (0.80, 0.81, 0.79), 0.72)
    roof_mat = material("Roof and interior base", (0.64, 0.66, 0.63), 0.88)
    wall_t = max(args.height * 0.008, 0.004)
    bevel = args.height * 0.00018
    back_holes, wing_holes = building_holes()
    seam = 0.00022
    bounds = FLOOR_BOUNDS

    def back_transform(u, t, z):
        return ((u - 0.5) * args.width, args.depth / 2 - wall_t / 2 - t, z * args.height)

    perforated_panel("Back wall", (0, 1, 0, 1), back_holes, wall_t,
                     back_transform, shell, collection, bevel)

    for side, label in ((-1, "Left wing"), (1, "Right wing")):
        def wing_transform(u, t, z, sign=side):
            return (sign * (args.width / 2 - wall_t / 2 - t),
                    (u - 0.5) * args.depth, z * args.height)
        perforated_panel(label, (0, 1, 0, 1), wing_holes, wall_t,
                         wing_transform, shell, collection, bevel)

    roof_t = max(args.height * 0.022, 0.008)
    roof_z = args.height - roof_t / 2
    box("Back roof deck", (0, args.depth * 0.24, roof_z),
        (args.width, args.depth * 0.52, roof_t), roof_mat, collection, bevel)
    box("Left roof deck", (-args.width * 0.27, 0, roof_z),
        (args.width * 0.46, args.depth, roof_t), roof_mat, collection, bevel)
    box("Right roof deck", (args.width * 0.27, 0, roof_z),
        (args.width * 0.46, args.depth, roof_t), roof_mat, collection, bevel)
    parapet_t = max(args.height * 0.018, 0.006)
    parapet_z = args.height - parapet_t / 2
    box("Outer back parapet", (0, args.depth / 2 - parapet_t / 2, parapet_z),
        (args.width, parapet_t, parapet_t), shell, collection, bevel)
    for side, label in ((-1, "Outer left parapet"), (1, "Outer right parapet")):
        box(label, (side * (args.width / 2 - parapet_t / 2), 0, parapet_z),
            (parapet_t, args.depth, parapet_t), shell, collection, bevel)

    root = bpy.data.objects.new("Building 03 - dimensions in meters", None)
    collection.objects.link(root)
    root["width_m"], root["depth_m"], root["height_m"] = args.width, args.depth, args.height
    root["reference"] = str(REFERENCE.relative_to(ROOT))
    root["dimension_basis"] = "Height 60 cm; width 52 cm and depth 40 cm selected to match the red-green light scene scale"
    root["inferred_geometry"] = "U-shaped six-level shell; hidden rear and interior construction inferred from visible facade"
    for obj in collection.objects:
        if obj.type == "MESH":
            obj.parent = root
    return collection, root


def setup_scene(args):
    scene = bpy.context.scene
    studio = bpy.data.collections.new("Studio - excluded from export")
    scene.collection.children.link(studio)
    height = args.height
    backdrop = material("Charcoal studio floor", (0.055, 0.065, 0.073), 0.96)
    ground = box("Studio floor", (0, 0, -height * 0.009),
                 (height * 2.8, height * 2.8, height * 0.016), backdrop, studio, 0)
    ground.hide_select = True
    cameras = []
    for name, location in (("Camera front", (0, -height * 3.0, height * 0.50)),
                           ("Camera perspective", (height * 1.25, -height * 2.7, height * 1.15))):
        bpy.ops.object.camera_add(location=location)
        camera = bpy.context.object
        camera.name = name
        for owner in list(camera.users_collection):
            owner.objects.unlink(camera)
        studio.objects.link(camera)
        aim(camera, (0, 0.02, height * 0.50))
        camera.data.type = "ORTHO"
        camera.data.ortho_scale = max(height * 1.20, args.width * 1.45, args.depth * 1.55)
        camera.data.clip_start = height * 0.01
        cameras.append(camera)
    for name, position, energy, size in (
        ("Key softbox", (-1.2, -1.6, 2.0), 5.5, 1.5),
        ("Fill softbox", (1.4, -0.6, 1.3), 3.0, 1.1),
        ("Roof rim light", (-0.4, 1.5, 1.7), 4.0, 1.0),
    ):
        bpy.ops.object.light_add(type="AREA", location=tuple(value * height for value in position))
        light = bpy.context.object
        light.name = name
        light.data.energy = energy * (height / 0.60) ** 2
        light.data.size = size * height
        aim(light, (0, 0, height * 0.5))
        for owner in list(light.users_collection):
            owner.objects.unlink(light)
        studio.objects.link(light)
    scene.world.use_nodes = True
    background = next(node for node in scene.world.node_tree.nodes if node.type == "BACKGROUND")
    background.inputs["Color"].default_value = (0.17, 0.20, 0.23, 1)
    background.inputs["Strength"].default_value = 0.35
    scene.render.engine = "BLENDER_EEVEE"
    scene.render.resolution_x, scene.render.resolution_y = 900, 1100
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    scene.view_settings.view_transform = "AgX"
    scene.camera = cameras[1]

    reference_collection = bpy.data.collections.new("Reference photograph - hidden")
    scene.collection.children.link(reference_collection)
    reference = bpy.data.objects.new("Original building 3 photograph", None)
    reference.empty_display_type = "IMAGE"
    reference.data = bpy.data.images.load(str(REFERENCE), check_existing=True)
    reference.empty_display_size = height
    reference.rotation_euler.x = math.pi / 2
    reference.location = (0, args.depth, height / 2)
    reference.hide_render = True
    reference_collection.objects.link(reference)
    reference.hide_set(True)
    return cameras


def verify_geometry(collection, args):
    import bmesh
    objects = [obj for obj in collection.objects if obj.type == "MESH"]
    bpy.context.view_layer.update()
    bounds = [obj.matrix_world @ Vector(corner) for obj in objects for corner in obj.bound_box]
    measured = tuple(max(getattr(v, axis) for v in bounds) - min(getattr(v, axis) for v in bounds)
                     for axis in ("x", "y", "z"))
    if any(abs(actual - expected) > 1e-7 for actual, expected in zip(measured, (args.width, args.depth, args.height))):
        for obj in objects:
            obj_bounds = [obj.matrix_world @ Vector(corner) for corner in obj.bound_box]
            print("OBJECT_BOUNDS", obj.name,
                  tuple(min(getattr(v, axis) for v in obj_bounds) for axis in ("x", "y", "z")),
                  tuple(max(getattr(v, axis) for v in obj_bounds) for axis in ("x", "y", "z")))
    for actual, expected in zip(measured, (args.width, args.depth, args.height)):
        if abs(actual - expected) > 1e-7:
            raise ValueError("Model dimensions differ: {}".format(measured))
    minimum = min(v.z for v in bounds)
    if abs(minimum) > 1e-7:
        raise ValueError("Model does not rest on Z=0: {}".format(minimum))
    for obj in objects:
        mesh = bmesh.new()
        try:
            mesh.from_mesh(obj.data)
            if any(not edge.is_manifold for edge in mesh.edges):
                raise ValueError("Non-manifold panel: {}".format(obj.name))
            if any(face.calc_area() < 1e-14 for face in mesh.faces):
                raise ValueError("Degenerate face: {}".format(obj.name))
        finally:
            mesh.free()
    print("VERIFIED_MODEL width={:.9f} depth={:.9f} height={:.9f} meshes={}".format(*measured, len(objects)))


def main():
    args = arguments()
    if not REFERENCE.is_file():
        raise FileNotFoundError(REFERENCE)
    args.output.mkdir(parents=True, exist_ok=True)
    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.object.delete(use_global=False)
    scene = bpy.context.scene
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.length_unit = "CENTIMETERS"
    collection, root = build_model(args)
    cameras = setup_scene(args)
    verify_geometry(collection, args)
    bpy.ops.object.select_all(action="DESELECT")
    for obj in collection.objects:
        obj.select_set(True)
    bpy.context.view_layer.objects.active = root
    bpy.ops.export_scene.gltf(filepath=str(args.output / (NAME + ".glb")),
                              export_format="GLB", export_yup=True, use_selection=True,
                              export_cameras=False, export_lights=False)
    bpy.ops.file.pack_all()
    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.wm.save_as_mainfile(filepath=str(args.output / (NAME + ".blend")))
    if not args.no_render:
        for camera, suffix in ((cameras[1], "_preview.png"), (cameras[0], "_front.png")):
            bpy.data.objects["Studio floor"].hide_render = camera == cameras[0]
            scene.camera = camera
            scene.render.filepath = str(args.output / (NAME + suffix))
            bpy.ops.render.render(write_still=True)
    print("BUILDING_OUTPUT {}".format(args.output))


if __name__ == "__main__":
    main()
