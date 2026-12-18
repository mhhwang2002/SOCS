"""Four reusable ABB/Panda layouts with Stanford obstacles or a compact fleet."""

from argparse import ArgumentParser
from dataclasses import replace
from itertools import product
from math import radians
from pathlib import Path

import numpy as np

from socs.collision_probe.benchmark_mesh import abb_input, mesh_item, panda_input, stl_triangles
from socs.collision_probe.benchmark_stanford_obstacles import ASSETS, OBSTACLES
from socs.collision_probe.kinematics import KinematicModel


ROBOT_TITLES = {"abb": "ABB IRB 120", "panda": "Franka Panda"}
FLEET_PITCH = {"abb": (0.64, 0.78), "panda": (0.68, 0.88)}
OBSTACLE_SCALE = {"abb": 1.5, "panda": 2.5}


def _template(robot):
    if robot == "abb":
        scene, _, model, poses = abb_input(with_kinematics=True)
        return scene["robots"][0]["links"], model.frames, tuple(poses[0]), "abb.link6"
    scene, _, model, poses = panda_input(with_kinematics=True)
    links = [link for link in scene["robots"][0]["links"] if not link["id"].endswith(".rod")]
    frames = [frame for frame in model.frames if frame.name.startswith("panda0.") and not frame.name.endswith(".rod")]
    return links, frames, tuple(poses[3][:7]), "panda0.panda_hand"


def _mount(links, frames, prefix, origin, yaw):
    renamed = {frame.name: f"{prefix}.{frame.name.split('.', 1)[1]}" for frame in frames}
    c, s = np.cos(yaw), np.sin(yaw)
    rotation = ((c, -s, 0), (s, c, 0), (0, 0, 1))
    moved_frames = [
        replace(frame, name=renamed[frame.name], offset=origin, rotation=rotation)
        if frame.parent is None
        else replace(frame, name=renamed[frame.name], parent=renamed[frame.parent])
        for frame in frames
    ]
    moved_links = [dict(link, id=renamed[link["id"]], parent=renamed.get(link["parent"])) for link in links]
    return moved_links, moved_frames, renamed


def _mesh_obstacle(name, index, anchor, size_factor):
    points = np.asarray(stl_triangles(ASSETS / OBSTACLES[name]), dtype=float)
    points = np.ascontiguousarray(points[..., (0, 2, 1)])
    points[..., 1] *= -1
    vertices = points.reshape(-1, 3)
    bottom, top = float(vertices[:, 2].min()), float(vertices[:, 2].max())
    tip = vertices[vertices[:, 2].argmax()].copy()
    scale = (anchor[2] + 0.025) / (top - bottom)
    vertices -= (tip[0], tip[1], bottom)
    vertices *= scale
    vertices += (anchor[0], anchor[1], 0)
    low, high = vertices.min(axis=0), vertices.max(axis=0)
    pivot = np.array(((low[0] + high[0]) / 2, (low[1] + high[1]) / 2, 0))
    vertices[:] = pivot + size_factor * (vertices - pivot)
    return mesh_item(f"{name}.{index}", None, points.tolist())


def make_layout(robot, arm_count):
    """Return a scene, kinematic model, display angles and obstacle witness poses."""
    if robot not in ROBOT_TITLES or arm_count not in (1, 10):
        raise ValueError("Expected an ABB or Panda layout with one or ten arms.")
    links, frames, neutral, tool = _template(robot)
    scene = {"id": f"{robot}_{arm_count}_layout", "robots": [], "obstacles": []}
    if arm_count == 1:
        mounted, frames, renamed = _mount(links, frames, f"{robot}1", (0, 0, 0), 0.)
        model = KinematicModel(frames)
        witnesses = [(radians(yaw), *neutral[1:]) for yaw in (-135, -45, 45, 135)]
        tool_id = renamed[tool]
        tool_mesh = next(link for link in mounted if link["id"] == tool_id)
        tool_center = np.asarray(tool_mesh["triangles"]).reshape(-1, 3).mean(axis=0)
        rotations, origins = model.world_frames(witnesses)
        i = model.indices[tool_id]
        anchors = rotations[:, i] @ tool_center + origins[:, i]
        scene["robots"].append({"links": mounted})
        scene["obstacles"] = [_mesh_obstacle(name, j // 2 + 1, anchor, OBSTACLE_SCALE[robot])
                              for j, (name, anchor) in enumerate(zip(
                                  ("bunny", "dragon", "bunny", "dragon"), anchors, strict=True))]
        return scene, model, (0., *neutral[1:]), witnesses

    fleet_frames, display = [], []
    dx, dy = FLEET_PITCH[robot]
    for i, (row, col) in enumerate(product(range(2), range(5)), 1):
        origin = ((col - 2) * dx, (row - 0.5) * dy, 0.)
        yaw = radians(90 if row == 0 else -90)
        mounted, arm_frames, _ = _mount(links, frames, f"{robot}{i}", origin, yaw)
        scene["robots"].append({"links": mounted})
        fleet_frames.extend(arm_frames)
        display.extend((radians(18 if col % 2 == 0 else -18), *neutral[1:]))
    return scene, KinematicModel(fleet_frames), tuple(display), ()


def render_all(directory, arm_counts=(1, 10)):
    from direct.showbase.ShowBase import ShowBase
    from panda3d.core import (
        AmbientLight, DirectionalLight, Filename, Geom, GeomNode, GeomTriangles, GeomVertexData, GeomVertexFormat,
        GeomVertexWriter, LineSegs, OrthographicLens, Point3, TextNode, Vec4, loadPrcFileData,
    )

    loadPrcFileData("", "window-type offscreen\nwin-size 1360 820\naudio-library-name null\nmultisamples 4")
    app = ShowBase(windowType="offscreen")
    app.setBackgroundColor(.92, .95, .98, 1)
    lens = OrthographicLens()
    app.cam.node().setLens(lens)
    ambient = AmbientLight("ambient")
    ambient.setColor(Vec4(.62, .62, .64, 1))
    app.render.setLight(app.render.attachNewNode(ambient))
    light = DirectionalLight("main")
    light.setColor(Vec4(.76, .73, .69, 1))
    light_node = app.render.attachNewNode(light)
    light_node.setHpr(-40, -65, 0)
    app.render.setLight(light_node)

    def mesh(parent, item, rotation, origin, color):
        data = GeomVertexData(item["id"], GeomVertexFormat.getV3n3(), Geom.UHStatic)
        verts = GeomVertexWriter(data, "vertex")
        norms = GeomVertexWriter(data, "normal")
        triangles = GeomTriangles(Geom.UHStatic)
        faces = np.asarray(item["triangles"]) @ rotation.T + origin
        for i, face in enumerate(faces):
            a, b, c = (Point3(*p) for p in face)
            normal = (b - a).cross(c - a)
            if normal.lengthSquared() > 0:
                normal.normalize()
            for v in (a, b, c):
                verts.addData3(v)
                norms.addData3(normal)
            triangles.addVertices(3 * i, 3 * i + 1, 3 * i + 2)
        geometry = Geom(data)
        geometry.addPrimitive(triangles)
        node = GeomNode(item["id"])
        node.addGeom(geometry)
        path = parent.attachNewNode(node)
        path.setColor(*color, 1)
        path.setTwoSided(True)

    def label(value, x, z, scale, color):
        node = TextNode(value)
        node.setText(value)
        node.setTextColor(*color, 1)
        path = app.aspect2d.attachNewNode(node)
        path.setPos(x, 0, z)
        path.setScale(scale)
        return path

    def grid(parent, width, depth):
        lines = LineSegs("floor grid")
        lines.setColor(.72, .78, .85, 1)
        for x in np.arange(-width, width + .001, .1):
            lines.moveTo(x, -depth, -.005)
            lines.drawTo(x, depth, -.005)
        for y in np.arange(-depth, depth + .001, .1):
            lines.moveTo(-width, y, -.005)
            lines.drawTo(width, y, -.005)
        parent.attachNewNode(lines.create())

    directory.mkdir(parents=True, exist_ok=True)
    try:
        for robot, count in product(ROBOT_TITLES, arm_counts):
            scene, model, angles, _ = make_layout(robot, count)
            group = app.render.attachNewNode(scene["id"])
            rotations, origins = model.world_frames([angles])
            palette = ((.93, .51, .16), (.78, .38, .11)) if robot == "abb" else (
                (.29, .52, .72), (.28, .64, .56))
            for i, assembly in enumerate(scene["robots"]):
                for link in assembly["links"]:
                    j = model.indices[link["id"]]
                    mesh(group, link, rotations[0, j], origins[0, j], palette[i // 5])
            for obstacle in scene["obstacles"]:
                color = (.18, .60, .48) if obstacle["id"].startswith("bunny") else (.51, .38, .69)
                mesh(group, obstacle, np.eye(3), np.zeros(3), color)
            if count == 1:
                grid(group, 1.0, 1.0)
                app.camera.setPos(2.4, -4.0, 4.5)
                app.camera.lookAt(0, 0, .32)
                lens.setFilmSize(*((2.66, 1.60) if robot == "abb" else (3.28, 1.98)))
                subtitle = f"1 robot  /  2 Stanford Bunnies + 2 Stanford Dragons  /  {OBSTACLE_SCALE[robot]:g}x scale"
            else:
                dx, dy = FLEET_PITCH[robot]
                grid(group, 1.9, .98)
                app.camera.setPos(1.7, -5.5, 5.7)
                app.camera.lookAt(0, 0, .43)
                lens.setFilmSize(4.38, 2.64)
                subtitle = f"10 robots  /  2 rows of 5  /  Base pitch {dx:.2f} m x {dy:.2f} m"
            title = label(ROBOT_TITLES[robot], -1.56, .86, .075, (.10, .17, .26))
            detail = label(subtitle, -1.56, .75, .039, (.23, .35, .47))
            app.graphicsEngine.renderFrame()
            app.graphicsEngine.renderFrame()
            path = directory / f"{robot}-{count}.png"
            if not app.win.saveScreenshot(Filename.fromOsSpecific(str(path.resolve()))):
                raise RuntimeError(f"Could not save {path}")
            print(path)
            for item in (group, title, detail):
                item.removeNode()
    finally:
        app.destroy()


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path(__file__).with_name("assets") / "layout_previews")
    render_all(parser.parse_args().output)
