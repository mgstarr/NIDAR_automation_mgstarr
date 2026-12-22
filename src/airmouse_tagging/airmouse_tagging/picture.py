"""The mission result as a picture: 2D map from above, 1 m grid, flown track, survivor tags (no ROS)."""

from __future__ import annotations

import cv2
import numpy as np

PX_PER_M = 60
MARGIN = 1.0                                    # m around the grid, for the cell numbers
GRID, NUMBERS = (225, 190, 150), (170, 90, 30)  # colours are BGR
TRACK, INK = (230, 130, 60), (30, 0, 190)
TAGGED, GLIMPSED = (50, 190, 0), (0, 150, 255)        # green, orange (as in RViz)


def result_picture(data, width: int, height: int, resolution: float, origin_xy, tags, grid,
                   names: dict[int, str], track=(), title: str = '') -> np.ndarray:
    """Draw the result; x points right and y up, as in RViz.

    Args:
        data: occupancy values row by row (-1 unknown, 0..100), as in nav_msgs/OccupancyGrid.
        origin_xy: map position of the lower left corner of the first cell [m].
        tags: the library's published tags (survivor_id, tag). grid: its GridRegistration.
        names: survivor_id -> name, as in inputs.name_survivors; the others are drawn orange with '?'.
        track: flown positions [(x, y), ...].
    """
    c = grid.cell_size_m
    corners = np.array([grid.grid_to_map([i * c, j * c]) for i in (0, grid.n_cells_x) for j in (0, grid.n_cells_y)])
    (x0, y0), (x1, y1) = corners.min(axis=0) - MARGIN, corners.max(axis=0) + MARGIN
    w, h = int((x1 - x0) * PX_PER_M), int((y1 - y0) * PX_PER_M)

    def px(x: float, y: float) -> tuple[int, int]:
        return int(round((x - x0) * PX_PER_M)), int(round((y1 - y) * PX_PER_M))

    occ = np.asarray(data, np.int16).reshape(height, width)
    grey = np.where(occ < 0, 200, np.where(occ >= 50, 0, 255)).astype(np.uint8)
    col = np.floor((x0 + (np.arange(w) + 0.5) / PX_PER_M - origin_xy[0]) / resolution).astype(int)
    row = np.floor((y1 - (np.arange(h) + 0.5) / PX_PER_M - origin_xy[1]) / resolution).astype(int)
    inside = np.ix_((row >= 0) & (row < height), (col >= 0) & (col < width))
    img = np.full((h, w), 200, np.uint8)
    img[inside] = grey[np.ix_(row[(row >= 0) & (row < height)], col[(col >= 0) & (col < width)])]
    img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)

    def text(s: str, x: float, y: float, size: float, color, bold: int = 1) -> None:
        (tw, th), _ = cv2.getTextSize(s, cv2.FONT_HERSHEY_SIMPLEX, size, bold)
        u, v = px(x, y)
        cv2.putText(img, s, (min(max(u - tw // 2, 2), w - tw - 2), v + th // 2), cv2.FONT_HERSHEY_SIMPLEX,
                    size, color, bold, cv2.LINE_AA)

    at = lambda i, j: tuple(float(v) for v in grid.grid_to_map([i * c, j * c]))  # noqa: E731
    colour = [TAGGED if pt.survivor_id in names else GLIMPSED for pt in tags]
    fill = img.copy()
    for pt, bgr in zip(tags, colour):
        i, j = pt.tag.cell[0] - grid.index_base, pt.tag.cell[1] - grid.index_base
        cv2.fillPoly(fill, [np.array([px(*at(i + a, j + b)) for a, b in ((0, 0), (1, 0), (1, 1), (0, 1))])], bgr)
    img = cv2.addWeighted(fill, 0.45, img, 0.55, 0)
    for i in range(grid.n_cells_x + 1):
        cv2.line(img, px(*at(i, 0)), px(*at(i, grid.n_cells_y)), GRID, 1)
    for j in range(grid.n_cells_y + 1):
        cv2.line(img, px(*at(0, j)), px(*at(grid.n_cells_x, j)), GRID, 1)
    for i in range(grid.n_cells_x):
        text(str(i + grid.index_base), *at(i + 0.5, -0.35), 0.5, NUMBERS)
    for j in range(grid.n_cells_y):
        text(str(j + grid.index_base), *at(-0.35, j + 0.5), 0.5, NUMBERS)
    if len(track) > 1:
        cv2.polylines(img, [np.array([px(*p) for p in track])], False, TRACK, 1, cv2.LINE_AA)
    for pt, bgr in zip(tags, colour):
        x, y = float(pt.tag.p_map_m[0]), float(pt.tag.p_map_m[1])
        cv2.circle(img, px(x, y), 9, bgr, -1, cv2.LINE_AA)
        cv2.circle(img, px(x, y), 9, (0, 0, 0), 2, cv2.LINE_AA)
        text(f"{names.get(pt.survivor_id, '?')} ({pt.tag.cell[0]},{pt.tag.cell[1]})", x, y + 0.4, 0.6, INK, 2)
    text(title, (x0 + x1) / 2, y1 - 0.35, 0.8, (0, 0, 0), 2)
    return img
