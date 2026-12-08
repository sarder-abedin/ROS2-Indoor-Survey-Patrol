"""The shared map's pure parts (screening/shared.py, docs/PLAN.md option B)."""

import math

import numpy as np
import pytest

from screening import shared as S


def room_grid(res=0.05):
    """A 10 m x 8 m room (walls) with a box at (6, 3)..(7, 4), origin (-1, -1)."""
    g = S.Grid(np.full((200, 240), S.FREE, dtype=np.int8), res, (-1.0, -1.0))
    pts = []
    for x in np.arange(0, 10, res / 2):
        pts += [(x, 0.0), (x, 8.0)]
    for y in np.arange(0, 8, res / 2):
        pts += [(0.0, y), (10.0, y)]
    for t in np.arange(0, 1, res / 2):
        pts += [(6 + t, 3.0), (6 + t, 4.0), (6.0, 3 + t), (7.0, 3 + t)]
    g.mark(np.array(pts), S.OCCUPIED)
    return g, np.array(pts)


def test_map_round_trip(tmp_path):
    g, _ = room_grid()
    g.data[0:5, 0:5] = S.UNKNOWN
    path = str(tmp_path / "m.yaml")
    S.write_map(g, path)
    back = S.read_map(path)
    assert back.shape == g.shape and back.res == g.res and back.origin == g.origin
    assert (back.data == g.data).all()


def test_nearest_wall_and_normals():
    g, _ = room_grid()
    m = S.MapMatcher(g)
    q, n, ok = m.pairs(np.array([[5.0, 0.4], [0.3, 4.0], [3.0, 4.0]]))
    assert ok[0] and abs(q[0, 1] - 0.0) < 0.05 and abs(abs(n[0, 1]) - 1) < 0.05
    assert ok[1] and abs(q[1, 0] - 0.0) < 0.05 and abs(abs(n[1, 0]) - 1) < 0.05
    assert not ok[2]                      # no wall within 1 m


@pytest.mark.parametrize("motion", [(0.3, -0.2, math.radians(3)), (-0.6, 0.4, math.radians(-6))])
def test_match_finds_the_motion(motion):
    g, pts = room_grid()
    rng = np.random.default_rng(1)
    scan = pts[rng.choice(len(pts), 800, replace=False)] + rng.normal(0, 0.01, (800, 2))
    seen = S.transform(scan, (0, 0, 0))
    # the scan as a wrong pose put it: moved by the inverse of `motion`
    c, s = math.cos(-motion[2]), math.sin(-motion[2])
    back = seen - np.array(motion[:2])
    wrong = np.stack([c * back[:, 0] - s * back[:, 1], s * back[:, 0] + c * back[:, 1]], 1)
    found, rms, share = S.MapMatcher(g).match(wrong)
    fixed = S.transform(wrong, found)
    assert np.median(np.hypot(*(fixed - seen).T)) < 0.05
    assert share > 0.8 and rms < 0.05


def test_rover_layer_marks_low_objects_and_track():
    g, _ = room_grid()
    floor = np.array([[x, y] for x in np.arange(1, 9, 0.1) for y in np.arange(1, 7, 0.1)])
    layer = S.rover_layer(g, low_obstacles=np.array([[3.0, 3.0]]), floor_seen=floor,
                          track_xy=np.array([[9.5, 7.5]]))
    assert layer.lookup(np.array([[3.0, 3.0]]))[0] == S.OCCUPIED     # the pump
    assert layer.lookup(np.array([[2.0, 2.0]]))[0] == S.FREE         # floor seen
    assert layer.lookup(np.array([[9.5, 7.5]]))[0] == S.FREE         # the rover drove there
    assert layer.lookup(np.array([[9.5, 1.5]]))[0] == S.UNKNOWN      # nobody saw it


def test_voxels_need_two_keyframes_and_the_rover_is_not_a_wall():
    v = S.Voxels(0.1)
    v.add(np.array([[1.05, 1.05, 0.35], [5.05, 5.05, 0.35]]))
    v.add(np.array([[1.05, 1.05, 0.35]]))
    keys = v.occupied()
    assert len(keys) == 1
    centres = v.centres(keys)
    assert len(S.remove_near_track(centres, np.array([[1.0, 1.0]]))) == 0
    assert len(S.remove_near_track(centres, np.array([[3.0, 3.0]]))) == 1


def test_hidden_behind_a_wall():
    v = 0.1
    wall = {(i, 60, k) for i in range(0, 300) for k in range(0, 30)}   # y 6.0..6.1, z 0..3
    camera = (12.0, 9.0, 2.0)
    assert S.hidden(camera, (12.0, 5.0, 1.2), wall, v)       # behind the wall
    assert not S.hidden(camera, (12.0, 6.2, 1.2), wall, v)   # on its near face


def _room_cloud(rng, shift=(0.0, 0.0)):
    """A keyframe: walls 0..3 m high, a pump box (6..7, 3..4) 1 m high, the floor at z -0.2."""
    pts = []
    for z in np.arange(-0.2, 2.8, 0.1):
        for x in np.arange(0, 10, 0.1):
            pts += [(x, 0.0, z), (x, 8.0, z)]
        for y in np.arange(0, 8, 0.1):
            pts += [(0.0, y, z), (10.0, y, z)]
    for z in np.arange(-0.2, 0.8, 0.1):
        for t in np.arange(0, 1, 0.1):
            pts += [(6 + t, 3.0, z), (6 + t, 4.0, z), (6.0, 3 + t, z), (7.0, 3 + t, z)]
    for x in np.arange(0.5, 9.5, 0.3):
        for y in np.arange(0.5, 7.5, 0.3):
            pts.append((x, y, -0.2))
    pts = np.array(pts) + rng.normal(0, 0.01, (len(pts), 3))
    pts[:, 0] += shift[0]
    pts[:, 1] += shift[1]
    return pts


def test_shared_map_build(tmp_path, monkeypatch):
    from screening import shared_map as SM
    rng = np.random.default_rng(2)
    survey = tmp_path / "survey"
    (survey / "rover").mkdir(parents=True)
    drone, _ = room_grid()
    drone.data[(drone.data == S.FREE)] = S.FREE
    S.write_map(drone, str(survey / "map.yaml"))
    # the drone map has no pump (it is below the slice); the rover's map has it, 0.2 m off
    rover, _ = room_grid()
    rover = SM.moved_grid(rover, (0.2, 0.0, 0.0))
    S.write_map(rover, str(survey / "rover" / "map.yaml"))
    (survey / "rover" / "track.csv").write_text("t,x,y,yaw\n1,2.0,6.0,0\n2,3.0,6.0,0\n")
    (survey / "bag").mkdir()
    (survey / "bag" / "metadata.yaml").write_text("x: 1\n")
    # keyframes: one right, one whose pose was 0.4 m off when it was taken, and two whose height
    # was 0.3 m too high (PX4's barometer drift): their floor must not become an obstacle
    high = _room_cloud(rng) + np.array([0.0, 0.0, 0.3])
    frames = [(1.0, (5, 4, 1.8), _room_cloud(rng)),
              (2.0, (5, 4, 1.8), _room_cloud(rng, (0.4, 0))),
              (3.0, (5, 4, 2.1), high), (4.0, (5, 4, 2.1), high.copy())]
    monkeypatch.setattr(SM, "read_keyframes", lambda bag: frames)
    # Gazebo's truth: the second keyframe's points lie 0.4 m east of the walls, so the drone was
    # truly 0.4 m west of its pose (4.6, 4); the correction moves it there
    (tmp_path / "drone_truth.csv").write_text(
        "t,true_x,true_y,true_yaw,amcl_x,amcl_y,amcl_yaw,error_m\n"
        "1.0,5,4,0,5,4,0,0\n2.0,4.6,4,0,5,4,0,0.4\n3.0,5,4,0,5,4,0,0\n4.0,5,4,0,5,4,0,0\n"
        "4.1,9,9,0,9,9,0,0\n")                    # the drone moved on: not the keyframe's error
    lines = SM.build(str(tmp_path), height_m=2.0, log=lambda *_: None)
    text = "\n".join(lines)
    assert "matched to its final map 4" in text
    spread = text.split("5 to 95 %: ")[1].split()
    low, high = float(spread[0]), float(spread[2])
    assert abs(low + 0.2) < 0.03 and abs(high - 0.1) < 0.03    # the 0.3 m drift is reported
    truth = text.split("before the correction median ")[1]
    assert "made worse by more than 0.2 m: 0" in truth
    assert "largest 0.40 m; after" in truth                    # the second keyframe's 0.4 m
    assert float(truth.split("after: median ")[1].split()[0]) < 0.05
    assert "(applied)" in text
    out = S.read_map(str(survey / "shared" / "rover_map.yaml"))
    near_pump = np.array([[x, 3.5] for x in np.arange(5.9, 6.15, 0.05)])
    assert (out.lookup(near_pump) == S.OCCUPIED).any()                 # the pump
    assert out.lookup(np.array([[3.0, 2.0]]))[0] == S.FREE             # floor the drone saw
    occ = out.centres(out.data == S.OCCUPIED)
    in_open = ((occ[:, 0] > 1.0) & (occ[:, 0] < 5.5) & (occ[:, 1] > 0.6) & (occ[:, 1] < 2.5))
    assert not in_open.any()                                    # the high keyframes' floor
    corr = (survey / "shared" / "corrections.csv").read_text().splitlines()
    tx = float(corr[2].split(",")[1])                         # the second keyframe
    assert abs(tx + 0.4) < 0.05
    v = np.load(survey / "shared" / "voxels.npz")
    assert len(v["keys"]) > 100


def test_keyframe_far_from_the_origin_with_a_wrong_heading_is_corrected():
    # run 20261208_110328: SLAM was up to 13 deg off at x 30 to 40 m. A turn about the map's
    # origin is metres of (tx, ty) there; the limit is on how far the drone's position moves.
    from screening import shared_map as SM
    g, pts = room_grid()
    far = S.Grid(g.data.copy(), g.res, (29.0, -1.0))           # the same room at x 30..40
    rng = np.random.default_rng(3)
    walls = pts[rng.choice(len(pts), 1500, replace=False)] + np.array([30.0, 0.0])
    truth = np.column_stack([walls, np.full(len(walls), 1.8)])
    drone = (35.0, 4.0)
    # the drone's pose was 8 deg and (0.3, 0.2) m off: its cloud lies turned about the drone
    th = math.radians(8)
    c, s = math.cos(th), math.sin(th)
    rel = truth[:, :2] - drone
    wrong = np.column_stack([drone[0] + c * rel[:, 0] - s * rel[:, 1] + 0.3,
                             drone[1] + s * rel[:, 0] + c * rel[:, 1] + 0.2, truth[:, 2]])
    seen_from = (drone[0] + 0.3, drone[1] + 0.2, 1.8)
    rows = SM.correct_keyframes([(1.0, seen_from, wrong)], far, height_m=2.0)
    _, motion, _, share, used = rows[0]
    assert used and share > 0.8
    assert math.hypot(motion[0], motion[1]) > 3.0              # (tx, ty) is metres ...
    assert SM.moved_by(motion, seen_from) < 0.5                 # ... the drone moves 0.36 m
    fixed = S.transform(wrong, motion)
    assert np.median(np.hypot(*(fixed[:, :2] - truth[:, :2]).T)) < 0.05
