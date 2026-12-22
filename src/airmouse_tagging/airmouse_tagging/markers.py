"""RViz picture of the tags: 1 m grid with cell numbers, and per survivor a coloured cell, a pin and a label."""

from __future__ import annotations

from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

TAGGED = ColorRGBA(r=0.0, g=0.75, b=0.2, a=1.0)         # green: seen often enough
GLIMPSED = ColorRGBA(r=1.0, g=0.6, b=0.0, a=1.0)        # orange, '?': seen only a few times so far
GRID = ColorRGBA(r=0.35, g=0.45, b=0.75, a=0.5)
INK = ColorRGBA(r=0.75, g=0.0, b=0.1, a=1.0)            # labels
PIN_HEIGHT = 1.2        # m
PER_TAG = ('cell', 'pin', 'pin_head', 'label')


def marker(ns: str, mid: int, kind: int, stamp, color: ColorRGBA, x=0.0, y=0.0, z=0.0,
           size=(0.0, 0.0, 0.0), text='') -> Marker:
    """One marker in the map frame."""
    m = Marker()
    m.header.frame_id, m.header.stamp = 'map', stamp
    m.ns, m.id, m.type, m.action, m.color, m.text = ns, mid, kind, Marker.ADD, color, text
    m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), float(z)
    m.pose.orientation.w = 1.0
    m.scale.x, m.scale.y, m.scale.z = (float(v) for v in size)
    return m


def grid_markers(grid, stamp) -> list[Marker]:
    """The 1 m reference grid with the cell numbers i (along x) and j (along y) at its edges."""
    lines = marker('grid', 0, Marker.LINE_LIST, stamp, GRID, z=0.01, size=(0.02, 0.0, 0.0))
    c, nx, ny = grid.cell_size_m, grid.n_cells_x, grid.n_cells_y
    out = [lines]

    def to_map(gx, gy):
        x, y = grid.grid_to_map([gx * c, gy * c])
        return float(x), float(y)

    for i in range(nx + 1):
        for j in (0, ny):
            x, y = to_map(i, j)
            lines.points.append(Point(x=x, y=y))
    for j in range(ny + 1):
        for i in (0, nx):
            x, y = to_map(i, j)
            lines.points.append(Point(x=x, y=y))
    names = [(i + 0.5, -0.4, i) for i in range(nx)] + [(-0.4, j + 0.5, j) for j in range(ny)]
    for k, (gx, gy, number) in enumerate(names):
        out.append(marker('grid_numbers', k, Marker.TEXT_VIEW_FACING, stamp, GRID, *to_map(gx, gy), 0.1,
                          (0.0, 0.0, 0.4), str(number + grid.index_base)))
        out[-1].color = ColorRGBA(r=0.6, g=0.7, b=1.0, a=1.0)
    return out


def tag_markers(published, grid, stamp, names: dict[int, str]) -> list[Marker]:
    """Cell, pin and label "S1 (3,5)" of every tag; `names` as in inputs.name_survivors. A removed
    tag deletes its markers."""
    out = []
    for pt in published:
        t, sid = pt.tag, pt.survivor_id
        if pt.removed or t.cell is None or t.p_map_m is None:
            for ns in PER_TAG:
                out.append(marker(ns, sid, Marker.CUBE, stamp, INK))
                out[-1].action = Marker.DELETE
            continue
        color = TAGGED if sid in names else GLIMPSED
        c = grid.cell_size_m
        cx, cy = grid.grid_to_map([(t.cell[0] - grid.index_base + 0.5) * c,
                                   (t.cell[1] - grid.index_base + 0.5) * c])
        x, y = t.p_map_m[0], t.p_map_m[1]
        out.append(marker('cell', sid, Marker.CUBE, stamp,
                          ColorRGBA(r=color.r, g=color.g, b=color.b, a=0.45), cx, cy, 0.02, (c, c, 0.02)))
        out.append(marker('pin', sid, Marker.CYLINDER, stamp, color, x, y, PIN_HEIGHT / 2,
                          (0.06, 0.06, PIN_HEIGHT)))
        out.append(marker('pin_head', sid, Marker.SPHERE, stamp, color, x, y, PIN_HEIGHT, (0.3, 0.3, 0.3)))
        out.append(marker('label', sid, Marker.TEXT_VIEW_FACING, stamp, INK, x, y + 0.45, PIN_HEIGHT + 0.3,
                          (0.0, 0.0, 0.5), f"{names.get(sid, '?')} ({t.cell[0]},{t.cell[1]})"))
    return out


def headline(text: str, grid, stamp) -> Marker:
    """One line of text above the arena: mission state, time, number of survivors tagged."""
    c = grid.cell_size_m
    x, y = grid.grid_to_map([grid.n_cells_x * c / 2, (grid.n_cells_y + 0.7) * c])
    return marker('headline', 0, Marker.TEXT_VIEW_FACING, stamp, ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0),
                  x, y, 0.1, (0.0, 0.0, 0.7), text)          # as wide as the arena at most


def array(markers: list[Marker]) -> MarkerArray:
    """MarkerArray of a marker list."""
    return MarkerArray(markers=markers)
