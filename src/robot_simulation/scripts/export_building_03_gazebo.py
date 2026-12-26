#!/usr/bin/env python3
"""导出建筑 3 的几何与配套文件，供 Gazebo 按米尺度加载。"""

from pathlib import Path
import xml.etree.ElementTree as ET

import bpy


OUTPUT = Path(__file__).resolve().parents[1] / "models" / "building_03"
NS = "http://www.collada.org/2005/11/COLLADASchema"
ET.register_namespace("", NS)


def add(parent, tag, text=None, **attributes):
    node = ET.SubElement(parent, tag, attributes)
    if text is not None:
        node.text = str(text)
    return node


def collada_mesh(path, objects):
    root = ET.Element("COLLADA", xmlns=NS, version="1.4.1")
    asset = add(root, "asset")
    add(asset, "created", "2026-10-07T00:00:00Z")
    add(asset, "modified", "2026-10-07T00:00:00Z")
    add(asset, "unit", name="meter", meter="1")
    add(asset, "up_axis", "Z_UP")
    effects, materials = add(root, "library_effects"), add(root, "library_materials")
    geometries = add(root, "library_geometries")
    visual = add(add(root, "library_visual_scenes"), "visual_scene", id="Scene", name="Scene")
    depsgraph = bpy.context.evaluated_depsgraph_get()
    groups = {}
    for obj in objects:
        evaluated = obj.evaluated_get(depsgraph)
        mesh = evaluated.to_mesh()
        try:
            mesh.calc_loop_triangles()
            for triangle in mesh.loop_triangles:
                mat = mesh.materials[triangle.material_index]
                color = tuple(mat.diffuse_color)
                positions, normals = groups.setdefault(color, ([], []))
                points = [evaluated.matrix_world @ mesh.vertices[i].co for i in triangle.vertices]
                normal = (points[1] - points[0]).cross(points[2] - points[0]).normalized()
                positions.extend(tuple(point) for point in points)
                normals.extend([tuple(normal)] * 3)
        finally:
            evaluated.to_mesh_clear()
    for index, (color, (positions, normals)) in enumerate(groups.items()):
        identity = "building03_{}".format(index)
        effect = add(effects, "effect", id=identity + "_effect")
        phong = add(add(add(effect, "profile_COMMON"), "technique", sid="common"), "phong")
        for channel in ("ambient", "diffuse"):
            add(add(phong, channel), "color", " ".join(map(str, color)))
        add(add(phong, "specular"), "color", "0.06 0.06 0.06 1")
        add(add(phong, "shininess"), "float", "8")
        mat = add(materials, "material", id=identity + "_material", name=identity)
        add(mat, "instance_effect", url="#" + identity + "_effect")
        geometry = add(geometries, "geometry", id=identity, name=identity)
        mesh_node = add(geometry, "mesh")
        for suffix, values in (("positions", positions), ("normals", normals)):
            source_id = identity + "_" + suffix
            source = add(mesh_node, "source", id=source_id)
            add(source, "float_array", " ".join("{:.9g}".format(v) for point in values for v in point),
                id=source_id + "_array", count=str(len(values) * 3))
            accessor = add(add(source, "technique_common"), "accessor", source="#" + source_id + "_array",
                           count=str(len(values)), stride="3")
            for axis in ("X", "Y", "Z"):
                add(accessor, "param", name=axis, type="float")
        vertices = add(mesh_node, "vertices", id=identity + "_vertices")
        add(vertices, "input", semantic="POSITION", source="#" + identity + "_positions")
        triangles = add(mesh_node, "triangles", count=str(len(positions) // 3), material=identity + "_symbol")
        add(triangles, "input", semantic="VERTEX", source="#" + identity + "_vertices", offset="0")
        add(triangles, "input", semantic="NORMAL", source="#" + identity + "_normals", offset="1")
        add(triangles, "p", " ".join("{} {}".format(i, i) for i in range(len(positions))))
        node = add(visual, "node", id=identity + "_node", name=identity, type="NODE")
        instance = add(node, "instance_geometry", url="#" + identity)
        bindings = add(add(instance, "bind_material"), "technique_common")
        add(bindings, "instance_material", symbol=identity + "_symbol", target="#" + identity + "_material")
    add(add(root, "scene"), "instance_visual_scene", url="#Scene")
    ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)
    print("COLLADA_TRIANGLES", sum(len(points) // 3 for points, _ in groups.values()))


def gazebo_files(output):
    root = ET.Element("sdf", version="1.5")
    model = add(root, "model", name="building_03")
    add(model, "static", "true")
    link = add(model, "link", name="body")
    visual = add(link, "visual", name="building_03_shell")
    mesh = add(add(visual, "geometry"), "mesh")
    add(mesh, "uri", "model://building_03/meshes/building_03.dae")
    add(mesh, "scale", "1 1 1")
    add(visual, "cast_shadows", "true")
    collisions = (
        ("left_wing", (-0.195, 0, 0.30), (0.13, 0.40, 0.60)),
        ("right_wing", (0.195, 0, 0.30), (0.13, 0.40, 0.60)),
        ("back_wing", (0, 0.175, 0.30), (0.52, 0.09, 0.60)),
    )
    for name, pose, size in collisions:
        collision = add(link, "collision", name=name)
        add(collision, "pose", "{} {} {} 0 0 0".format(*pose))
        add(add(add(collision, "geometry"), "box"), "size", "{} {} {}".format(*size))
    ET.ElementTree(root).write(output / "model.sdf", encoding="utf-8", xml_declaration=True)
    config = ET.Element("model")
    add(config, "name", "building_03")
    add(config, "version", "1.0")
    add(config, "sdf", "model.sdf", version="1.5")
    add(config, "description", "White U-shaped six-level building reconstructed from 楼3.jpg; width 0.52 m, depth 0.40 m, height 0.60 m.")
    ET.ElementTree(config).write(output / "model.config", encoding="utf-8")


def main():
    collection = bpy.data.collections["Building 03 - editable shell"]
    objects = [obj for obj in collection.objects if obj.type == "MESH"]
    (OUTPUT / "meshes").mkdir(parents=True, exist_ok=True)
    collada_mesh(OUTPUT / "meshes" / "building_03.dae", objects)
    gazebo_files(OUTPUT)
    print("GAZEBO_MODEL", OUTPUT)


if __name__ == "__main__":
    main()
