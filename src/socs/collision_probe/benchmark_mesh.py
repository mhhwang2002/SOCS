"""Load ABB IRB 120 and Panda Two Rod collision benchmark inputs."""

import json
from math import cos, pi, sin, tau
from pathlib import Path
from struct import iter_unpack, unpack_from
from xml.etree import ElementTree


IDENTITY = ((1, 0, 0), (0, 1, 0), (0, 0, 1))


def stl_triangles(path):
    data = path.read_bytes()
    count, = unpack_from("<I", data, 80)
    if len(data) != 84 + count * 50:
        raise ValueError(f"Expected a binary STL: {path}")
    return [tuple(record[start:start + 3] for start in (3, 6, 9))
            for record in iter_unpack("<12fH", memoryview(data)[84:])]


def mesh_item(identifier, parent, triangles):
    axes = list(zip(*(vertex for face in triangles for vertex in face), strict=True))
    lower = tuple(map(min, axes))
    upper = tuple(map(max, axes))
    return {
        "id": identifier, "parent": parent, "triangles": triangles,
        "box": {"center": [(a + b) / 2 for a, b in zip(lower, upper)],
                "half": [(b - a) / 2 for a, b in zip(lower, upper)]},
    }


def box_item(identifier, center, size):
    vertices = [tuple(value + side / 2 * (1 if mask & (1 << axis) else -1)
                      for axis, (value, side) in enumerate(zip(center, size, strict=True)))
                for mask in range(8)]
    faces = ((0, 1, 3, 2), (4, 5, 7, 6), (0, 1, 5, 4),
             (2, 3, 7, 6), (0, 2, 6, 4), (1, 3, 7, 5))
    triangles = [(vertices[i], vertices[j], vertices[k]) for a, b, c, d in faces
                 for i, j, k in ((a, b, c), (a, c, d))]
    return mesh_item(identifier, None, triangles)


def abb_input(with_contact=False, *, with_kinematics=False):
    from examples.SpotWeldCell.abb_triangle import ASSET, local_link_boxes, robot_boxes
    from examples.SpotWeldCell.rrt_fixture_demo import BASE, CLAMPS, FIXTURE, GOAL, START

    geometry = json.loads(ASSET.read_text(encoding="utf-8"))
    links = []
    filenames = ["base_link.stl", *(f"link_{i}.stl" for i in range(1, 7))]
    for index, name in enumerate(filenames):
        parent = links[-1]["id"] if links else None
        links.append(mesh_item(f"abb.link{index}", parent,
                               stl_triangles(ASSET.parent / "visual" / name)))
    reference_boxes = [(name, (0, 0, 0), size) for name, _, size in local_link_boxes(geometry)]
    poses = []
    joint_angles = []
    for step in range(41):
        fraction = step / 40
        angles = tuple(a + fraction * (b - a) for a, b in zip(START, GOAL, strict=True))
        joint_angles.append(angles)
        boxes = robot_boxes(BASE, angles, geometry["joints"], reference_boxes)
        poses.append({link["id"]: {"origin": box.center, "basis": box.axes}
                      for link, (_, box) in zip(links, boxes[:len(links)], strict=True)})
    clamp = ("Raised test clamp", (.43, 0, .42), (.09, .09, .15)) if with_contact else CLAMPS["detour"]
    scene = {"id": "abb_irb120_raised_clamp" if with_contact else "abb_irb120_detour",
             "robots": [{"links": links}],
             "obstacles": [box_item(*spec) for spec in (FIXTURE, clamp)],
             "initialTransforms": poses[0]}
    if not with_kinematics:
        return scene, poses

    from .kinematics import KinematicFrame, KinematicModel

    base_origin, heading = BASE
    rotation = ((cos(heading), -sin(heading), 0), (sin(heading), cos(heading), 0), (0, 0, 1))
    frames = [KinematicFrame(links[0]["id"], None, base_origin, rotation)]
    for link, (offset, axis) in zip(links[1:], geometry["joints"], strict=True):
        frames.append(KinematicFrame(link["id"], link["parent"], tuple(offset), axis=IDENTITY[axis]))
    return scene, poses, KinematicModel(frames), joint_angles


def panda_input(*, with_kinematics=False):
    import numpy as np

    directory = Path(__file__).with_name("data") / "panda_two_rod"
    urdf = ElementTree.parse(directory / "panda.urdf").getroot()
    srdf = ElementTree.parse(directory / "panda_two_rod.srdf").getroot()

    def vector(element, name, fallback="0 0 0"):
        value = element.get(name, fallback) if element is not None else fallback
        return np.array(tuple(map(float, value.split())))

    def rotate(axis, angle):
        x, y, z = axis
        skew = np.array(((0, -z, y), (z, 0, -x), (-y, x, 0)))
        return np.eye(3) + sin(angle) * skew + (1 - cos(angle)) * (skew @ skew)

    def origin(element):
        r, p, y = vector(element, "rpy")
        return rotate(IDENTITY[2], y) @ rotate(IDENTITY[1], p) @ rotate(IDENTITY[0], r), vector(element, "xyz")

    joints = [(joint.get("name"), joint.get("type"), joint.find("parent").get("link"),
               joint.find("child").get("link"), origin(joint.find("origin")), vector(joint.find("axis"), "xyz"))
              for joint in urdf.findall("joint")]
    parent_map = {child: parent for _, _, parent, child, _, _ in joints}
    meshes = {}
    for link in urdf.findall("link"):
        collision = link.find("collision")
        if collision is None:
            continue
        name = link.get("name")
        mesh = collision.find("geometry/mesh")
        rotation, translation = origin(collision.find("origin"))
        path = directory / "meshes" / "collision" / Path(mesh.get("filename")).name
        meshes[name] = (np.array(stl_triangles(path)) @ rotation.T + translation).tolist()

    # The public scene mounts cylinders along hand X. Tessellate both engines' rods identically.
    ring = [(0, 0.015 * cos(tau * i / 32), 0.015 * sin(tau * i / 32)) for i in range(32)]
    low = [(-.25, y, z) for _, y, z in ring]
    high = [(.25, y, z) for _, y, z in ring]
    rod = []
    for i in range(len(ring)):
        j = (i + 1) % len(ring)
        rod.extend([(low[i], low[j], high[j]), (low[i], high[j], high[i]),
                    ((-.25, 0, 0), low[j], low[i]), ((.25, 0, 0), high[i], high[j])])
    meshes["rod"] = rod
    parent_map["rod"] = "panda_hand"

    def collision_parent(name):
        parent = parent_map.get(name)
        while parent is not None and parent not in meshes:
            parent = parent_map.get(parent)
        return parent

    def key(robot, name):
        return f"panda{robot}.{name}"

    robots = []
    for robot in range(2):
        links = []
        for name, triangles in meshes.items():
            parent = collision_parent(name)
            links.append(mesh_item(key(robot, name), key(robot, parent) if parent else None, triangles))
        robots.append({"links": links})
    segments = ((0, 0, .6, 2), (.75, 0, .5, 2), (-.75, 0, .5, 2),
                (.4, .55, .2, .9), (.4, -.55, .2, .9), (-.4, .55, .2, .9), (-.4, -.55, .2, .9))
    obstacles = [box_item(f"table.{i}", (x, y, .05), (length, width, .1))
                 for i, (x, y, length, width) in enumerate(segments)]

    poses = []
    joint_angles = []
    for group in srdf.findall("group_state"):
        if group.get("group") != "panda_multi_arm":
            continue
        values = {joint.get("name"): float(joint.get("value")) for joint in group.findall("joint")}
        joint_angles.append([values[name.replace("panda_", f"panda{robot}_", 1)]
                             for robot in range(2) for name, kind, *_ in joints if kind == "revolute"])
        pose = {}
        for robot, (base_x, base_yaw) in enumerate(((.4, pi), (-.4, 0))):
            frames = {"panda_link0": (rotate(IDENTITY[2], base_yaw), np.array((base_x, 0, .1)))}
            for name, kind, parent, child, (offset_rotation, offset), axis in joints:
                rotation, translation = frames[parent]
                shift = translation + rotation @ offset
                rotation = rotation @ offset_rotation
                if kind == "revolute":
                    angle = values[name.replace("panda_", f"panda{robot}_", 1)]
                    rotation = rotation @ rotate(axis, angle)
                elif kind == "prismatic":
                    shift += rotation @ (axis * .02)
                frames[child] = rotation, shift
            rotation, translation = frames["panda_hand"]
            frames["rod"] = rotation, translation + rotation @ np.array((0, 0, -.005))
            for name in meshes:
                rotation, translation = frames[name]
                pose[key(robot, name)] = {"origin": translation.tolist(), "basis": rotation.T.tolist()}
        poses.append(pose)
    scene = {"id": "panda_two_rod", "robots": robots, "obstacles": obstacles, "initialTransforms": poses[0]}
    if not with_kinematics:
        return scene, poses

    from .kinematics import KinematicFrame, KinematicModel

    frames = []
    for robot, (base_x, base_yaw) in enumerate(((.4, pi), (-.4, 0))):
        frames.append(KinematicFrame(key(robot, "panda_link0"), None, (base_x, 0, .1),
                                     rotate(IDENTITY[2], base_yaw)))
        for _, kind, parent, child, (rotation, offset), axis in joints:
            if kind == "prismatic":
                offset = offset + rotation @ (axis * .02)
            frames.append(KinematicFrame(key(robot, child), key(robot, parent), tuple(offset),
                                         rotation, tuple(axis) if kind == "revolute" else None))
        frames.append(KinematicFrame(key(robot, "rod"), key(robot, "panda_hand"), (0, 0, -.005)))
    return scene, poses, KinematicModel(frames), joint_angles

