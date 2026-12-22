"""Map frontiers and clustering (no ROS imports).

Public API (explorer_node, grid_sim):

    mask = frontier_mask(grid)                          # free cells next to unknown cells
    clusters = cluster_cells(mask, info, min_size=6)    # 8-connected clusters, small ones dropped
    clusters = map_frontiers(grid, info, min_size=6)    # both steps

    Cluster: cells (N x 2 int array of (row, col)), size (N), centroid (x, y) in metres,
             anchor (row, col): the cluster cell closest to the centroid (always on the cluster)

Grid convention as in grid_utils: int8 (rows, cols), row 0 = lowest y, -1 unknown,
values >= 50 occupied, others free. "Next to" = 4-neighbour (up, down, left, right).
Clusters are 8-connected and come out in a fixed order (by their first cell in row-major order),
with their cells in row-major order, so results are deterministic.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy import ndimage

from airmouse_nav.core.grid_utils import OCCUPIED_THRESHOLD, GridInfo, cell_to_world


@dataclass(frozen=True)
class Cluster:
    """A connected group of target cells (map frontier or view frontier)."""

    cells: np.ndarray                 # (N, 2) int (row, col)
    size: int
    centroid: tuple[float, float]     # metres, map frame
    anchor: tuple[int, int]           # cluster cell nearest the centroid


def free_mask(grid: np.ndarray) -> np.ndarray:
    """Known free cells."""
    return (grid >= 0) & (grid < OCCUPIED_THRESHOLD)


def frontier_mask(grid: np.ndarray) -> np.ndarray:
    """Free cells with at least one unknown 4-neighbour (cells off the grid do not count)."""
    unknown = grid < 0
    near = np.zeros_like(unknown)
    near[1:, :] |= unknown[:-1, :]
    near[:-1, :] |= unknown[1:, :]
    near[:, 1:] |= unknown[:, :-1]
    near[:, :-1] |= unknown[:, 1:]
    return free_mask(grid) & near


def cluster_cells(mask: np.ndarray, info: GridInfo, min_size: int = 6) -> list[Cluster]:
    """Group True cells into 8-connected clusters; drop clusters below `min_size` cells."""
    labels, n = ndimage.label(mask, structure=np.ones((3, 3), int))
    if n == 0:
        return []
    where = np.flatnonzero(labels)                              # row-major
    label = labels.ravel()[where]
    where = where[np.argsort(label, kind='stable')]
    ends = np.cumsum(np.bincount(label)[1:])
    clusters = []
    for members in np.split(where, ends[:-1]):
        if members.size < min_size:
            continue
        cells = np.column_stack(np.divmod(members, info.cols))
        centre = cells.mean(axis=0)
        k = int(np.argmin(((cells - centre) ** 2).sum(axis=1)))
        clusters.append(Cluster(cells=cells, size=int(members.size),
                                centroid=(info.origin_x + float(centre[1] + 0.5) * info.resolution,
                                          info.origin_y + float(centre[0] + 0.5) * info.resolution),
                                anchor=(int(cells[k, 0]), int(cells[k, 1]))))
    # Same order as a row-major scan meets them.
    return sorted(clusters, key=lambda c: (int(c.cells[0, 0]), int(c.cells[0, 1])))


def map_frontiers(grid: np.ndarray, info: GridInfo, min_size: int = 6) -> list[Cluster]:
    """Map frontier clusters of an occupancy grid."""
    return cluster_cells(frontier_mask(grid), info, min_size)


def anchor_xy(info: GridInfo, cluster: Cluster) -> tuple[float, float]:
    """Map-frame centre of the cluster's anchor cell."""
    return cell_to_world(info, *cluster.anchor)
