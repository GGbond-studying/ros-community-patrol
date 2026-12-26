#!/usr/bin/env python3
"""将建筑 2 的 Blender 场景导出为以米为单位的 Gazebo Classic 模型。"""

from pathlib import Path
import xml.etree.ElementTree as ET

import bpy


OUTPUT = Path(__file__).resolve().parents[1] / "models" / "building_02"
NS = "http://www.collada.org/2005/11/COLLADASchema"
SCALE = 2.5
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
                positions, normals = groups.setdefault(tuple(mat.diffuse_color), ([], []))
                points = [evaluated.matrix_world @ mesh.vertices[i].co * SCALE
                          for i in triangle.vertices]
                normal = (points[1] - points[0]).cross(points[2] - points[0]).normalized()
                positions.extend(tuple(point) for point in points)
                normals.extend([tuple(normal)] * 3)
        finally:
            evaluated.to_mesh_clear()
    for index, (color, (positions, normals)) in enumerate(groups.items()):
        identity = "building02_{}".format(index)
        effect = add(effects, "effect", id=identity + "_effect")
        phong = add(add(add(effect, "profile_COMMON"), "technique", sid="common"), "phong")
        for channel in ("ambient", "diffuse"):
            add(add(phong, channel), "color", " ".join(map(str, color)))
        add(add(phong, "specular"), "color", "0.06 0.06 0.06 1")
        add(add(phong, "shininess"), "float", "8")
        mat = add(materials, "material", id=identity + "_material", name=identity)
        add(mat, "instance_effect", url="#" + identity + "_effect")
        geometry = add(geometries, "geometry", id=identity, name=identity)
        mesh = add(geometry, "mesh")
        for suffix, values in (("positions", positions), ("normals", normals)):
            source_id = identity + "_" + suffix
            source = add(mesh, "source", id=source_id)
            add(source, "float_array", " ".join("{:.9g}".format(v) for point in values for v in point),
                id=source_id + "_array", count=str(len(values) * 3))
            accessor = add(add(source, "technique_common"), "accessor", source="#" + source_id + "_array",
                           count=str(len(values)), stride="3")
            for axis in ("X", "Y", "Z"):
                add(accessor, "param", name=axis, type="float")
        vertices = add(mesh, "vertices", id=identity + "_vertices")
        add(vertices, "input", semantic="POSITION", source="#" + identity + "_positions")
        triangles = add(mesh, "triangles", count=str(len(positions) // 3), material=identity + "_symbol")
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
    model = add(root, "model", name="building_02")
    add(model, "static", "true")
    link = add(model, "link", name="body")
    visual = add(link, "visual", name="white_perforated_shell")
    mesh = add(add(visual, "geometry"), "mesh")
    add(mesh, "uri", "model://building_02/meshes/building_02.dae")
    add(mesh, "scale", "1 1 1")
    add(visual, "cast_shadows", "true")
    collision = add(link, "collision", name="building_footprint")
    add(collision, "pose", "0 0 0.3 0 0 0")
    add(add(add(collision, "geometry"), "box"), "size", "0.36 0.225 0.60")
    ET.ElementTree(root).write(output / "model.sdf", encoding="utf-8", xml_declaration=True)
    config = ET.Element("model")
    add(config, "name", "building_02")
    add(config, "version", "1.0")
    add(config, "sdf", "model.sdf", version="1.5")
    add(config, "description", "White perforated building: width 0.36 m, depth 0.225 m, height 0.60 m. Front faces -Y.")
    ET.ElementTree(config).write(output / "model.config", encoding="utf-8", xml_declaration=True)


def main():
    objects = [obj for obj in bpy.data.collections["Building 02 - editable shell"].objects
               if obj.type == "MESH"]
    (OUTPUT / "meshes").mkdir(parents=True, exist_ok=True)
    collada_mesh(OUTPUT / "meshes" / "building_02.dae", objects)
    gazebo_files(OUTPUT)
    print("GAZEBO_MODEL", OUTPUT)


if __name__ == "__main__":
    main()
