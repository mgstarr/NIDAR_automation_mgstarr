"""Tests of airmouse_tagging without a running ROS system: our messages in, tags out."""

import math
import sys
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from airmouse_tagging.inputs import (DEFAULTS, detections_input, forget_glimpses,  # noqa: E402
                                     library_config, map_pose_input, name_survivors, person_only,
                                     transform_matrix)
from airmouse_tagging.walls import straight_walls  # noqa: E402
from survivor_tagging_ros.runtime import TaggerRuntime  # noqa: E402

W, H, F = 424, 240, 223.0
K = [F, 0, 212.0, 0, F, 120.0, 0, 0, 1.0]
MOUNT = np.array([[0, 0, 1, 0.17], [-1, 0, 0, 0], [0, -1, 0, 0.02], [0, 0, 0, 1.0]])
IDENTITY = NS(x=0.0, y=0.0, z=0.0, w=1.0)
ORIGIN = NS(x=0.0, y=0.0, z=0.0)


def stamp(t: float):
    """Seconds -> builtin_interfaces/Time look-alike."""
    ns = int(round(t * 1e9))
    return NS(sec=ns // 10 ** 9, nanosec=ns % 10 ** 9)


def odom(t: float, x: float, y: float, yaw: float):
    """/odom message look-alike."""
    q = NS(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
    return NS(header=NS(stamp=stamp(t), frame_id='odom'),
              pose=NS(pose=NS(position=NS(x=x, y=y, z=1.2), orientation=q),
                      covariance=(np.eye(6) * 1e-3).ravel().tolist()))


def view(t: float, x: float, y: float, yaw: float, person: tuple[float, float]):
    """What the camera delivers: depth image and detection of a person 0.4 m wide, 0.3 m deep."""
    dx, dy = person[0] - x, person[1] - y
    ahead = math.cos(yaw) * dx + math.sin(yaw) * dy - 0.17
    left = -math.sin(yaw) * dx + math.cos(yaw) * dy
    u, half = 212 - F * left / ahead, F * 0.2 / ahead
    depth = np.full((H, W), min(ahead + 1.0, 3.0), np.float32)
    a, b = int(max(0, u - half)), int(min(W, u + half))
    depth[60:200, a:b] = ahead - 0.15                      # its visible front
    head = NS(stamp=stamp(t), frame_id='camera_optical_frame')
    image = NS(header=head, encoding='32FC1', width=W, height=H, step=4 * W, is_bigendian=0,
               data=depth.tobytes())
    det = NS(bbox=NS(center=NS(position=NS(x=(a + b) / 2, y=130.0)), size_x=float(b - a), size_y=140.0),
             results=[NS(hypothesis=NS(score=0.8, class_id='person'))])
    return image, NS(header=head, detections=[det])


class Tagger:
    """The library behind our conversions."""

    def __init__(self, mount=MOUNT, walls=None, **params):
        self.now, self.mount, self.walls = 0.0, mount, walls
        adapter_cfg, cfg = library_config({**DEFAULTS, **params}, mount)
        self.rt = TaggerRuntime(adapter_cfg, cfg, lambda: int(self.now * 1e9), lambda key, data: None,
                                rebuild_in_thread=False)
        self.rt.on_camera_info(NS(k=K, width=W, height=H, distortion_model='plumb_bob', d=[]))

    def see(self, t, x, y, yaw, person, shift=ORIGIN, turn=IDENTITY):
        """One detection from a pose in the odom frame; map -> odom = (shift, turn)."""
        self.show(t, x, y, yaw, *view(t, x, y, yaw, person), shift, turn)

    def show(self, t, x, y, yaw, image, dets, shift=ORIGIN, turn=IDENTITY):
        """One picture with its detections, fed as the node does it."""
        self.now = t + 0.1
        self.rt.on_pose(map_pose_input(odom(t - 0.01, x, y, yaw), shift, turn))
        boxes, own = detections_input(dets, W, H), map_pose_input(odom(t, x, y, yaw), shift, turn).pose.pose
        image, found = person_only(image, [d.bbox_xyxy for d in boxes.detections], K,
                                   transform_matrix(own.position, own.orientation) @ self.mount, self.walls)
        boxes.detections = [d for d, person in zip(boxes.detections, found) if person]
        if boxes.detections:
            assert self.rt.on_depth(image) is None
            self.rt.on_detections(boxes)
        self.rt.on_pose(map_pose_input(odom(t + 0.01, x, y, yaw), shift, turn))

    def tags(self):
        """(cell, x, y, status name) of every current tag."""
        return [(pt.tag.cell, *pt.tag.p_map_m[:2], pt.tag.status.name)
                for pt in self.rt.pipeline.published() if not pt.removed]


def test_survivor_lands_in_its_cell() -> None:
    """Seven views of a survivor at (5.0, 1.3) on the map: one confirmed tag, right cell, < 5 cm off."""
    g = Tagger()
    for k in range(7):
        g.see(10 + 0.33 * k, 2.5 + 0.1 * k, 1.0, 0.1, (5.0, 1.3))
    (cell, x, y, status), = g.tags()
    assert cell == (5, 8)               # floor(5.0 + 0.6), floor(1.3 + 7.2)
    assert math.hypot(x - 5.0, y - 1.3) < 0.05 and status == 'CONFIRMED'


def room(person: bool, wall_end: bool, **params) -> list:
    """Tags after seven pictures from x = 2.2 m on, camera 30 degrees down, box around (4.0, 0.0).

    There: a person 0.18 m wide (0.5 m with the arms, which the box holds too), or nobody. Behind it, at
    x = 4.5 m, a wall; with `wall_end` also a wall at x = 3.1 m that ends in the middle of the corridor and
    hides the left half of the person."""
    s, c = math.sin(math.radians(30)), math.cos(math.radians(30))
    mount = np.array([[0, -s, c, 0.17], [-1, 0, 0, 0], [0, -c, -s, 0.02], [0, 0, 0, 1.0]])
    v, u = np.mgrid[0:H, 0:W] + 0.5
    rx, ry, rz = np.moveaxis(np.stack([(u - 212) / F, (v - 120) / F, np.ones((H, W))], -1) @ mount[:3, :3].T, -1, 0)
    g = Tagger(mount, **params)
    for i in range(7):
        x, t = 2.2 + 0.05 * i, 10 + 0.33 * i
        with np.errstate(divide='ignore'):
            floor, across, front = np.where(rz < 0, -1.22 / rz, np.inf), (4.5 - x - 0.17) / rx, (3.85 - x - 0.17) / rx
            depth = np.minimum(floor, across)
            outline = (abs(front * ry) < 0.09) & (abs(1.22 + front * rz - 0.875) < 0.875)
            if person:
                depth = np.minimum(depth, np.where(outline, front, np.inf))
            if wall_end:
                end = (3.1 - x - 0.17) / rx
                depth = np.minimum(depth, np.where((end * ry > 0.02) & (end * ry < 1.5), end, np.inf))
        rows, half = np.flatnonzero(outline.any(axis=1)), F * 0.27 / front[outline].min()
        head = NS(stamp=stamp(t), frame_id='camera_optical_frame')
        det = NS(bbox=NS(center=NS(position=NS(x=212.0, y=(rows[0] + rows[-1]) / 2)), size_x=2 * half,
                         size_y=float(rows[-1] - rows[0])),
                 results=[NS(hypothesis=NS(score=0.8, class_id='person'))])
        g.show(t, x, 0.0, 0.0, NS(header=head, encoding='32FC1', width=W, height=H, step=4 * W, is_bigendian=0,
                                  data=depth.astype(np.float32).tobytes()), NS(header=head, detections=[det]))
    return g.tags()


def walls_of_the_room() -> tuple:
    """The two walls of `room` on a map of 6 x 4 m."""
    occ = np.zeros((80, 120), np.int8)
    occ[:, 90:92] = 100                                         # x = 4.5 m
    occ[41:70, 62:64] = 100                                     # x = 3.1 m, y = 0.02 to 1.5 m
    return straight_walls(occ.ravel(), 120, 80, 0.05), 0.05, (0.0, -2.0)


def test_wall_close_behind_a_person() -> None:
    """With the walls of the map the tag is at the person, without them much nearer to the wall."""
    (_, x, y, _), = room(person=True, wall_end=False, walls=walls_of_the_room())
    assert math.hypot(x - 4.0, y) < 0.06
    (_, x, y, _), = room(person=True, wall_end=False)
    assert math.hypot(x - 4.0, y) > 0.2


def test_person_half_hidden_by_the_end_of_a_wall() -> None:
    """With the walls of the map the tag is at the person; without them there is none, or a wrong one."""
    (_, x, y, _), = room(person=True, wall_end=True, walls=walls_of_the_room())
    assert math.hypot(x - 4.0, y) < 0.12
    assert all(math.hypot(x - 4.0, y) > 0.5 for _, x, y, _ in room(person=True, wall_end=True))


def test_a_pattern_on_a_wall_is_no_survivor() -> None:
    """The detector takes the end of a wall for a person: no tag, because the map knows the wall."""
    assert room(person=False, wall_end=True, walls=walls_of_the_room()) == []


def test_two_survivors_and_a_revisit() -> None:
    """Two survivors 1.5 m apart are two tags; seeing the first one again later adds no third."""
    g = Tagger()
    for k in range(6):
        g.see(10 + 0.33 * k, 2.0, 0.0, 0.0, (4.5, 0.2))
    for k in range(6):
        g.see(20 + 0.33 * k, 2.0, 1.5, 0.0, (4.5, 1.7))
    for k in range(6):
        g.see(60 + 0.33 * k, 4.4, 2.0, -math.pi / 2, (4.5, 0.2))
    assert len(g.tags()) == 2


def test_one_glimpse_is_forgotten() -> None:
    """Fewer than min_sightings pictures (a false hit): gone after candidate_timeout."""
    g = Tagger()
    for k in range(DEFAULTS['min_sightings'] - 1):
        g.see(10 + 0.33 * k, 2.0, 0.0, 0.0, (4.0, 0.0))
    assert len(g.tags()) == 1
    g.now = 20.0 + DEFAULTS['candidate_timeout']
    forget_glimpses(g.rt, int(g.now * 1e9))
    g.rt.tick()
    assert g.tags() == []


def test_position_uses_map_to_odom() -> None:
    """The tag is in the map frame: odom pose moved by the map -> odom transform (0.5 m, 90 deg)."""
    g = Tagger()
    turn = NS(x=0.0, y=0.0, z=math.sin(math.pi / 4), w=math.cos(math.pi / 4))
    for k in range(6):
        g.see(10 + 0.33 * k, 1.0, 0.0, 0.0, (3.5, 0.0), NS(x=0.5, y=0.0, z=0.0), turn)
    (_, x, y, _), = g.tags()
    assert math.hypot(x - 0.5, y - 3.5) < 0.05


def test_grid_covers_the_arena() -> None:
    """15 x 15 cells for the 14.4 m arena, starting at its corner."""
    _, cfg = library_config(DEFAULTS, MOUNT)
    assert (cfg.value('grid.n_cells_x'), cfg.value('grid.n_cells_y')) == (15, 15)
    assert tuple(cfg.value('grid.origin_in_map_m')) == (-0.6, -7.2)


def test_box_is_clipped_to_the_image() -> None:
    """A detector box a little outside the picture is cut, not refused."""
    det = NS(bbox=NS(center=NS(position=NS(x=420.0, y=5.0)), size_x=20.0, size_y=30.0),
             results=[NS(hypothesis=NS(score=0.5, class_id='person'))])
    out = detections_input(NS(header=None, detections=[det]), W, H)
    assert out.detections[0].bbox_xyxy == (410.0, 0.0, 424, 20.0)


def test_markers() -> None:
    """RViz: grid, then cell + pin + label per tag; a withdrawn tag deletes its markers."""
    markers = pytest.importorskip('airmouse_tagging.markers')
    from builtin_interfaces.msg import Time
    from dataclasses import replace
    g = Tagger()
    for k in range(6):
        g.see(10 + 0.33 * k, 2.0, 0.0, 0.0, (4.0, 0.0))
    published, grid = g.rt.pipeline.published(), g.rt.pipeline.grid
    names = {}
    name_survivors(published, 5, names)
    drawn = markers.tag_markers(published, grid, Time(), names)
    assert [m.ns for m in drawn] == ['cell', 'pin', 'pin_head', 'label']
    assert drawn[3].text == 'S1 (4,7)' and drawn[1].color == markers.TAGGED
    glimpse = markers.tag_markers(published, grid, Time(), {})
    assert glimpse[3].text == '? (4,7)' and glimpse[1].color == markers.GLIMPSED
    assert (round(drawn[0].pose.position.x, 2), round(drawn[0].pose.position.y, 2)) == (3.9, 0.3)
    gone = markers.tag_markers([replace(published[0], removed=True)], grid, Time(), names)
    assert all(m.action == m.DELETE for m in gone) and len(gone) == 4
    assert len(markers.grid_markers(grid, Time())[0].points) == 4 * 16


def test_survivors_are_numbered_in_the_order_of_tagging() -> None:
    """A glimpse does not use up a number, and a survivor keeps its number."""
    tag = lambda sid, n: NS(survivor_id=sid, removed=False, tag=NS(observation_count=n))   # noqa: E731
    names = {}
    name_survivors([tag(0, 2), tag(1, 5), tag(2, 3)], 5, names)
    assert names == {1: 'S1'}
    name_survivors([tag(1, 9), tag(2, 6), tag(3, 4)], 5, names)
    assert names == {1: 'S1', 2: 'S2'}


def test_result_picture() -> None:
    """A green pin at the survivor's place, walls black, unknown grey, y up."""
    picture = pytest.importorskip('airmouse_tagging.picture')
    g = Tagger()
    for k in range(6):
        g.see(10 + 0.33 * k, 2.0, 0.0, 0.0, (3.9, 0.3))
    data = np.zeros((288, 288), np.int8)                    # 14.4 m at 0.05 m, all free
    data[-20:, :] = 100                                     # wall along y = ymax
    data[:20, :] = -1                                       # unknown along y = ymin
    published = g.rt.pipeline.published()
    img = picture.result_picture(data.ravel(), 288, 288, 0.05, (-0.6, -7.2), published, g.rt.pipeline.grid,
                                 {published[0].survivor_id: 'S1'}, [(0, 0), (2, 0)], 'DONE 10:00')
    def at(x, y):                                           # noqa: E306
        return img[int((7.8 + 1.0 - y) * picture.PX_PER_M), int((x + 1.6) * picture.PX_PER_M)].tolist()
    assert at(3.9, 0.3) == list(picture.TAGGED)
    assert max(at(9.45, 6.55)) < 60 and at(9.45, -6.55) == [200, 200, 200] and at(9.45, 3.35) == [255, 255, 255]
