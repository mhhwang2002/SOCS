"""Render planar AABB sweeps and spatial OBB sweeps in Panda3D."""

from itertools import product

from socs.spatial import Sweep


def draw_sweep(parent, sweep: Sweep, color, *, height=.022, opacity=.23, thickness=1.):
    """Attach a filled 2D sweep or a 3D wireframe and return its scene node."""
    from panda3d.core import (Geom, GeomLines, GeomNode, GeomTriangles, GeomVertexData,
                              GeomVertexFormat, GeomVertexWriter, TransparencyAttrib)

    data = GeomVertexData("occupancy sweep", GeomVertexFormat.getV3(), Geom.UHStatic)
    writer = GeomVertexWriter(data, "vertex")
    if sweep.dimension == 2:
        primitive = GeomTriangles(Geom.UHStatic)
        for index, box in enumerate(sweep.regions):
            left, bottom = box.lower
            right, top = box.upper
            for x, y in ((left, bottom), (right, bottom), (right, top), (left, top)):
                writer.addData3(x, y, height)
            first = index * 4
            primitive.addVertices(first, first + 1, first + 2)
            primitive.addVertices(first, first + 2, first + 3)
    elif sweep.dimension == 3:
        primitive = GeomLines(Geom.UHStatic)
        signs = tuple(product((-1, 1), repeat=3))
        for index, box in enumerate(sweep.regions):
            first = index * len(signs)
            for corner, direction in enumerate(signs):
                writer.addData3(*(center + sum(sign * half * axis[coord]
                                               for sign, half, axis in zip(
                                                   direction, box.half_sizes, box.axes, strict=True))
                                  for coord, center in enumerate(box.center)))
                for axis, stride in enumerate((4, 2, 1)):
                    if direction[axis] < 0:
                        primitive.addVertices(first + corner, first + corner + stride)
    else:
        raise ValueError("Panda3D sweep rendering supports 2D and 3D sweeps")

    geom = Geom(data)
    geom.addPrimitive(primitive)
    node = GeomNode("occupancy sweep")
    node.addGeom(geom)
    result = parent.attachNewNode(node)
    if sweep.dimension == 2:
        result.setColor(*color[:3], opacity)
        result.setTransparency(TransparencyAttrib.MAlpha)
        result.setDepthWrite(False)
        result.setTwoSided(True)
    else:
        result.setColor(*color)
        result.setRenderModeThickness(thickness)
    return result
