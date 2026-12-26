#!/usr/bin/env python3
"""依据建筑 2 参考照片构建带镂空窗洞的白色建筑模型。"""

import argparse
import math
from pathlib import Path
import sys

import bpy
from mathutils import Vector


ROOT = Path(__file__).resolve().parents[3]
REFERENCE = ROOT / "场地物料" / "实物图" / "楼2.jpg"
OUTPUT = ROOT / "src" / "robot_simulation" / "models" / "building_02_3d"
NAME = "building_02_3d"
LEVELS = (0.181, 0.315, 0.449, 0.583, 0.717, 0.851, 0.966)
WINDOW_COLUMNS = ((0.073, 0.189), (0.240, 0.356),
                  (0.644, 0.760), (0.811, 0.927))


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--height", type=float, default=0.24, help="Height in meters")
    parser.add_argument("--width", type=float, default=0.144, help="Width in meters")
    parser.add_argument("--depth", type=float, default=0.09, help="Depth in meters")
    parser.add_argument("--output", type=Path, default=OUTPUT)
    parser.add_argument("--samples", type=int, default=32)
    parser.add_argument("--no-render", action="store_true")
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else [])
    for name in ("height", "width", "depth"):
        if not math.isfinite(getattr(args, name)) or getattr(args, name) <= 0:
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
    # 按窗洞边界分割实体单元，只保留外表面，减少重叠的内部几何。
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
    transom = bottom + (top - bottom) * 0.70
    return [(left, right, transom + bar / 2, top),
            (left, middle - bar / 2, bottom, transom - bar / 2),
            (middle + bar / 2, right, bottom, transom - bar / 2)]


def central_panes():
    result = []
    rows = (0.185, 0.219, 0.252, 0.316, 0.352, 0.385,
            0.449, 0.485, 0.519, 0.583, 0.619, 0.653,
            0.717, 0.753, 0.787, 0.851, 0.873)
    for lower, upper in zip(rows, rows[1:]):
        for left, right in ((0.405, 0.451), (0.451, 0.549), (0.549, 0.595)):
            result.append((left + 0.004, right - 0.004, lower + 0.002, upper - 0.002))
    return result


def front_holes():
    holes = central_panes()
    for level in LEVELS[:5]:
        for left, right in WINDOW_COLUMNS:
            holes.extend(window_panes(left, right, level + 0.035, level + 0.109, 0.005))

    edges = ([0.030 + (0.405 - 0.030) * i / 8 for i in range(9)]
             + [0.451, 0.549, 0.595]
             + [0.595 + (0.970 - 0.595) * i / 8 for i in range(1, 9)])
    for left, right in zip(edges, edges[1:]):
        for bottom, top in ((0.873, 0.927), (0.927, 0.953)):
            holes.append((left + 0.004, right - 0.004, bottom + 0.002, top - 0.002))

    # 底层两端建立 T 形开口，中部配置三列贯通门框。
    for left, right in ((0.071, 0.270), (0.730, 0.929)):
        middle = (left + right) / 2
        for x0, x1 in ((left, left + 0.059), (left + 0.065, right - 0.065),
                       (right - 0.059, right)):
            holes.append((x0, x1, 0.108, 0.148))
            holes.append((x0, x1, 0.052, 0.102))
        for x0, x1 in ((middle - 0.069, middle - 0.003), (middle + 0.003, middle + 0.069)):
            holes.append((x0, x1, 0.019, 0.052))
    for left, right in ((0.365, 0.424), (0.430, 0.570), (0.576, 0.635)):
        for bottom, top in ((0.021, 0.055), (0.061, 0.116), (0.122, 0.147)):
            holes.append((left, right, bottom, top))
    return holes


def build_model(args):
    collection = bpy.data.collections.new("Building 02 - editable shell")
    bpy.context.scene.collection.children.link(collection)
    shell = material("White satin model board", (0.78, 0.79, 0.77), 0.72)
    floor = material("Interior base and roof", (0.65, 0.67, 0.64), 0.88)
    thickness = args.height * 0.0035
    bevel = args.height * 0.00018
    front = lambda u, t, z: ((u - 0.5) * args.width, -args.depth / 2 + thickness / 2 + t, z * args.height)
    back = lambda u, t, z: ((0.5 - u) * args.width, args.depth / 2 - thickness / 2 - t, z * args.height)
    holes = front_holes()
    boundaries = (0, *LEVELS[:-1], 1)
    seam = 0.00022
    for label, transform in (("Front", front), ("Back inferred", back)):
        for level, (bottom, top) in enumerate(zip(boundaries, boundaries[1:])):
            perforated_panel("{} - panel {:02d}".format(label, level + 1),
                             (0, 1, bottom + (seam if level else 0),
                              top - (seam if top < 1 else 0)),
                             holes, thickness, transform, shell, collection, bevel)

    side_holes = []
    for level in LEVELS[:5]:
        for left, right in ((0.105, 0.300), (0.402, 0.598), (0.700, 0.895)):
            side_holes.extend(window_panes(left, right, level + 0.035, level + 0.109, 0.008))
    for index in range(12):
        left = 0.05 + index * 0.90 / 12
        side_holes.extend(((left + 0.004, left + 0.071, 0.875, 0.924),
                           (left + 0.004, left + 0.071, 0.930, 0.952)))
    for left, right in ((0.11, 0.30), (0.40, 0.60), (0.70, 0.89)):
        side_holes.extend(window_panes(left, right, 0.035, 0.148, 0.007))
    for sign, label in ((-1, "Left inferred"), (1, "Right inferred")):
        transform = lambda u, t, z, s=sign: (s * (args.width / 2 - thickness / 2 - t),
                                           s * (u - 0.5) * (args.depth - 2 * thickness),
                                           z * args.height)
        for level, (bottom, top) in enumerate(zip(boundaries, boundaries[1:])):
            perforated_panel("{} - panel {:02d}".format(label, level + 1),
                             (0, 1, bottom + (seam if level else 0),
                              top - (seam if top < 1 else 0)),
                             side_holes, thickness, transform, shell, collection, bevel)

    interior_size = (args.width - 2 * thickness, args.depth - 2 * thickness, thickness)
    box("Interior ground slab", (0, 0, thickness / 2), interior_size, floor, collection, bevel)
    box("Flat roof below parapet", (0, 0, args.height * 0.975), interior_size,
        floor, collection, bevel)
    root = bpy.data.objects.new("Building 02 - dimensions in meters", None)
    collection.objects.link(root)
    root["width_m"], root["depth_m"], root["height_m"] = args.width, args.depth, args.height
    root["reference"] = str(REFERENCE.relative_to(ROOT))
    root["dimension_basis"] = "Height 24 cm from material list; width, depth estimated unless overridden"
    root["inferred_geometry"] = "Back, side window patterns and roof; front openings match photograph"
    for obj in collection.objects:
        if obj.type == "MESH":
            obj.parent = root
    return collection, root


def aim(obj, target):
    obj.rotation_euler = (Vector(target) - obj.location).to_track_quat("-Z", "Y").to_euler()


def setup_scene(args):
    scene = bpy.context.scene
    studio = bpy.data.collections.new("Studio - excluded from export")
    scene.collection.children.link(studio)
    height = args.height
    backdrop = material("Charcoal studio floor", (0.055, 0.065, 0.073), 0.96)
    ground = box("Studio floor", (0, 0, -height * 0.009),
                 (height * 200, height * 200, height * 0.016), backdrop, studio, 0)
    ground.hide_select = True
    cameras = []
    for name, location in (("Camera front", (0, -height * 3, height * 0.50)),
                           ("Camera perspective", (height * 1.05, -height * 2.8, height * 1.18))):
        bpy.ops.object.camera_add(location=location)
        camera = bpy.context.object
        camera.name = name
        for owner in list(camera.users_collection):
            owner.objects.unlink(camera)
        studio.objects.link(camera)
        aim(camera, (0, 0, height * 0.50))
        camera.data.type = "ORTHO"
        camera.data.ortho_scale = max(height * 1.22, args.width * 1.55, args.depth * 1.6)
        camera.data.clip_start = height * 0.01
        cameras.append(camera)
    for name, position, energy, size in (
        ("Key softbox", (-1.1, -1.6, 2.0), 5.5, 1.5),
        ("Fill softbox", (1.4, -0.5, 1.3), 3.0, 1.1),
        ("Roof rim light", (-0.4, 1.5, 1.7), 4.0, 1.0),
    ):
        bpy.ops.object.light_add(type="AREA", location=tuple(value * height for value in position))
        light = bpy.context.object
        light.name = name
        light.data.energy = energy * (height / 0.24) ** 2
        light.data.size = size * height
        aim(light, (0, 0, height * 0.5))
        for owner in list(light.users_collection):
            owner.objects.unlink(light)
        studio.objects.link(light)
    scene.world.use_nodes = True
    background = next(node for node in scene.world.node_tree.nodes if node.type == "BACKGROUND")
    background.inputs["Color"].default_value = (0.17, 0.20, 0.23, 1)
    background.inputs["Strength"].default_value = 0.35
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = args.samples
    scene.cycles.use_denoising = True
    scene.render.resolution_x, scene.render.resolution_y = 900, 1200
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    scene.view_settings.view_transform = "AgX"
    scene.camera = cameras[1]

    reference_collection = bpy.data.collections.new("Reference photograph - hidden")
    scene.collection.children.link(reference_collection)
    reference = bpy.data.objects.new("Original building 2 photograph", None)
    reference.empty_display_type = "IMAGE"
    reference.data = bpy.data.images.load(str(REFERENCE), check_existing=True)
    reference.empty_display_size = height
    reference.rotation_euler.x = math.pi / 2
    reference.location = (0, args.depth, height / 2)
    reference.hide_render = True
    reference_collection.objects.link(reference)
    reference.hide_set(True)
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == "VIEW_3D":
                area.spaces.active.region_3d.view_perspective = "CAMERA"
                area.spaces.active.clip_start = height * 0.01
                area.spaces.active.shading.color_type = "MATERIAL"
    return cameras


def verify_geometry(collection, args):
    import bmesh

    objects = [obj for obj in collection.objects if obj.type == "MESH"]
    bpy.context.view_layer.update()
    bounds = [obj.matrix_world @ Vector(corner) for obj in objects for corner in obj.bound_box]
    measured = tuple(max(getattr(v, axis) for v in bounds) - min(getattr(v, axis) for v in bounds)
                     for axis in ("x", "y", "z"))
    for actual, expected in zip(measured, (args.width, args.depth, args.height)):
        if abs(actual - expected) > 1e-7:
            raise ValueError("Model dimensions differ: {}".format(measured))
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
    scene.render.filepath = str(args.output / (NAME + "_preview.png"))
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
