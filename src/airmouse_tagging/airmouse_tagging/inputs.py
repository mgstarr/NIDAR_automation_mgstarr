"""What the tagging library needs, built from our topics and parameters (no ROS imports).

library_config   our parameters + the camera mount -> the library's configuration
detections_input vision_msgs/Detection2DArray      -> the library's detection message
person_only      depth image + boxes + walls       -> depth image with only the person left in each box
map_pose_input   /odom message + TF map -> odom    -> base_link pose in the map frame
grid_request     new position of the grid on the map -> the library's registration request
Messages are only read by attribute, so the tests use plain objects.
"""

from __future__ import annotations

import math
from types import SimpleNamespace

import numpy as np

from survivor_tagging.config import Config, default_config
from survivor_tagging_ros.adapters import AdapterConfig, depth_image_to_raw

MAP_FRAME, BODY_FRAME = 'map', 'base_link'
FLOOR = 0.15                # m above the floor: lower points do not belong to a person
PERSON_SHARE = 0.1          # a person fills more than this part of the middle of the box

# Parameters of survivor_tagger_node and their defaults (config/tagging.yaml explains them).
DEFAULTS = {
    'arena_bounds': [-0.6, 13.8, -7.2, 7.2],
    'cell_size': 1.0,
    'depth_min': 0.3,
    'depth_max': 3.0,
    'depth_noise': 0.0075,
    'body_depth_offset': 0.15,
    'ignore_walls': True,
    'sighting_sigma': 0.2,
    'position_sigma': 0.08,
    'min_sightings': 5,
    'candidate_timeout': 60.0,
    'confirm_probability': 0.9,
    'final_policy': 'confirmed_plus_provisional_top1',
}


def library_config(p: dict, mount: np.ndarray) -> tuple[AdapterConfig, Config]:
    """Configuration of the tagging library.

    Args:
        p: parameter values, keys as in DEFAULTS.
        mount: 4x4 pose of the camera's optical frame in base_link.

    Returns:
        (adapter configuration, library configuration).
    """
    xmin, xmax, ymin, ymax = (float(v) for v in p['arena_bounds'])
    cell = float(p['cell_size'])
    cfg = default_config()
    cfg.apply_overrides({
        'cam.detections_use_depth_aligned_frame': True,     # one image grid for colour and depth
        'extr.T_body_camera': np.asarray(mount, float).tolist(),
        'extr.T_body_camera_cov': np.diag([0.01 ** 2] * 3 + [math.radians(1.0) ** 2] * 3).tolist(),
        'extr.version': 1,
        'clock.camera_to_pose_offset_ns': 0,                # camera and pose share the ROS clock
        'clock.offset_uncertainty_ns': 0,
        'l1.depth_min_m': float(p['depth_min']),
        'l1.depth_max_m': float(p['depth_max']),
        'l1.depth_noise_model': [0.0, 0.0, float(p['depth_noise'])],    # sigma = depth_noise * z^2
        'l1.body_depth_offset_m': float(p['body_depth_offset']),
        'l2.max_interp_gap_s': 0.1,                         # /odom comes every 0.02 s
        'l2.max_rgb_depth_skew_s': 0.02,
        'l2.pose_mode': 'full_3d',
        'grid.cell_size_m': cell,
        'grid.n_cells_x': math.ceil((xmax - xmin) / cell - 1e-6),
        'grid.n_cells_y': math.ceil((ymax - ymin) / cell - 1e-6),
        'grid.origin_in_map_m': [xmin, ymin],
        'grid.yaw_map_to_grid_rad': 0.0,
        'grid.axis_flip_x': False,
        'grid.axis_flip_y': False,
        'grid.index_base': 0,
        'grid.numbering': 'ij',
        'grid.registration_valid': True,
        'grid.origin_sigma_m': float(p['position_sigma']),
        'grid.yaw_sigma_rad': 0.0,
        'l4.obs_model_sigma_m': float(p['sighting_sigma']),
        'l4.confirm_min_obs': int(p['min_sightings']),
        'l4.candidate_timeout_s': float(p['candidate_timeout']),
        'l4.confirm_prob': float(p['confirm_probability']),
        'l5.correction_source': 'none',                     # loop closure is off: nothing to correct
        'l5.end_of_mission_commit_policy': str(p['final_policy']),
    }, reference='airmouse_bringup/config/tagging.yaml')
    return AdapterConfig(map_frame_id=MAP_FRAME, body_frame_id=BODY_FRAME, body_convention='FLU',
                         clock_domain='ros_time', depth_aligned_to_color=True), cfg


def detections_input(msg, width: int, height: int) -> SimpleNamespace:
    """Detection2DArray (box centre + size) -> boxes as corners, clipped to the image."""
    dets = []
    for d in msg.detections:
        cx, cy = d.bbox.center.position.x, d.bbox.center.position.y
        w, h = d.bbox.size_x / 2, d.bbox.size_y / 2
        hyp = d.results[0].hypothesis
        dets.append(SimpleNamespace(
            bbox_xyxy=(max(0.0, cx - w), max(0.0, cy - h), min(width, cx + w), min(height, cy + h)),
            confidence=min(1.0, max(0.0, hyp.score)), class_name=hyp.class_id, tracking_id=-1,
            source_image_width=width, source_image_height=height))
    return SimpleNamespace(header=msg.header, detections=dets)


def person_only(depth, boxes, k, camera: np.ndarray, walls=None) -> tuple[SimpleNamespace, list[bool]]:
    """Depth image in which only the person is left inside each box: floor and walls there are blank (0).

    The walls come from our own map: the wall behind a person, a wall in front of a person who is partly
    hidden, or a painted pattern that the detector took for a person (then nothing is left).

    Args:
        depth: sensor_msgs/Image.
        boxes: (x1, y1, x2, y2) in pixels, inside the image.
        k: camera matrix, row by row (CameraInfo.k).
        camera: 4x4 pose of the camera's optical frame on the map (z = 0 is the floor).
        walls: (cells, resolution, origin): walls.straight_walls and the geometry of the map, or None.

    Returns:
        (depth image, per box whether a person is left).
    """
    raw, metres = depth_image_to_raw(depth)
    height, width = raw.shape
    boxed, person, found = np.zeros(raw.shape, bool), np.zeros(raw.shape, bool), []
    for x1, y1, x2, y2 in boxes:
        x1, y1, x2, y2 = int(x1), int(y1), math.ceil(x2), math.ceil(y2)
        z = raw[y1:y2, x1:x2] * metres
        v, u = np.mgrid[y1:y2, x1:x2] + 0.5
        ray = np.stack([(u - k[2]) / k[0], (v - k[5]) / k[4], np.ones(u.shape)], axis=-1)
        point = (ray @ camera[:3, :3].T) * z[..., None] + camera[:3, 3]
        left = (z > 0) & (point[..., 2] > FLOOR)
        if walls is not None:
            cells, resolution, origin = walls
            col = np.floor((point[..., 0] - origin[0]) / resolution).astype(int)
            row = np.floor((point[..., 1] - origin[1]) / resolution).astype(int)
            known = (row >= 0) & (row < cells.shape[0]) & (col >= 0) & (col < cells.shape[1])
            left[known] &= ~cells[row[known], col[known]]
        my, mx = int(0.15 * (y2 - y1)), int(0.15 * (x2 - x1))
        middle = (slice(my, y2 - y1 - my), slice(mx, x2 - x1 - mx))
        found.append(bool(left[middle].sum() > PERSON_SHARE * (z[middle] > 0).sum()))
        boxed[y1:y2, x1:x2] = True
        person[y1:y2, x1:x2] |= left
    raw = np.where(boxed & ~person, 0, raw).astype(raw.dtype)
    return SimpleNamespace(header=depth.header, encoding=depth.encoding, height=height, width=width,
                           step=width * raw.itemsize, is_bigendian=0, data=raw.tobytes()), found


def rotation(w: float, x: float, y: float, z: float) -> np.ndarray:
    """Rotation matrix of a unit quaternion."""
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def transform_matrix(t, q) -> np.ndarray:
    """4x4 matrix of a translation (x, y, z) and a quaternion (x, y, z, w) message."""
    m = np.eye(4)
    m[:3, :3], m[:3, 3] = rotation(q.w, q.x, q.y, q.z), (t.x, t.y, t.z)
    return m


def map_pose_input(odom, t, q) -> SimpleNamespace:
    """Pose of base_link in the map frame: map -> odom (t, q) applied to an /odom message.

    The covariance is turned into the map frame too and made exactly symmetric (the library
    rejects one that is not; the EKF's differs in the last digits)."""
    r = rotation(q.w, q.x, q.y, q.z)
    p, o = odom.pose.pose.position, odom.pose.pose.orientation
    xyz = r @ np.array([p.x, p.y, p.z]) + np.array([t.x, t.y, t.z])
    ow = q.w * o.w - q.x * o.x - q.y * o.y - q.z * o.z
    ox = q.w * o.x + q.x * o.w + q.y * o.z - q.z * o.y
    oy = q.w * o.y - q.x * o.z + q.y * o.w + q.z * o.x
    oz = q.w * o.z + q.x * o.y - q.y * o.x + q.z * o.w
    n = math.sqrt(ow * ow + ox * ox + oy * oy + oz * oz)
    j = np.zeros((6, 6))
    j[:3, :3] = j[3:, 3:] = r
    cov = j @ np.asarray(odom.pose.covariance, float).reshape(6, 6) @ j.T
    cov = 0.5 * (cov + cov.T)
    return SimpleNamespace(
        header=SimpleNamespace(stamp=odom.header.stamp, frame_id=MAP_FRAME), child_frame_id=BODY_FRAME,
        pose=SimpleNamespace(
            pose=SimpleNamespace(position=SimpleNamespace(x=xyz[0], y=xyz[1], z=xyz[2]),
                                 orientation=SimpleNamespace(w=ow / n, x=ox / n, y=oy / n, z=oz / n)),
            covariance=cov.ravel().tolist()))


def grid_request(grid, yaw: float, corner: tuple[float, float]) -> SimpleNamespace:
    """SetGridRegistration request that moves `grid` to a new direction [rad] and corner [m] on the map."""
    return SimpleNamespace(
        origin_in_map_m=corner, yaw_map_to_grid_rad=yaw, axis_flip_x=grid.flip_x, axis_flip_y=grid.flip_y,
        index_base=grid.index_base, numbering=grid.numbering, cell_size_m=grid.cell_size_m,
        n_cells_x=grid.n_cells_x or 0, n_cells_y=grid.n_cells_y or 0, version=grid.version + 1, valid=True)


def forget_glimpses(runtime, now_ns: int) -> None:
    """Withdraw tags seen fewer than min_sightings times and not again within candidate_timeout.

    The library applies this time-out only when the next survivor is seen; without this call a
    false hit would stay on the map until then. The shorter list goes out with the next tick.
    """
    with runtime.lock:
        pipeline = runtime.pipeline
        dropped = pipeline.l4.n_dropped
        pipeline.l4.advance(now_ns)
        if pipeline.l4.n_dropped != dropped:
            pipeline._dirty = True


def name_survivors(published, min_sightings: int, names: dict[int, str]) -> None:
    """Give every survivor seen often enough to count its name: S1, S2, ... in the order of tagging.

    `names` maps the library's id to the name; a tag without one is only a glimpse so far. (The ids
    themselves have gaps, every short glimpse uses one up. How certain the grid cell is, is a separate
    question: someone standing on a cell border never gets a certain cell.)
    """
    for pt in published:
        if pt.survivor_id not in names and not pt.removed and pt.tag.observation_count >= min_sightings:
            names[pt.survivor_id] = f'S{len(names) + 1}'
