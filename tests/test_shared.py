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
    rover, room = room_grid()
    rover = S.Grid(np.full((300, 240), S.FREE, dtype=np.int8), rover.res, rover.origin)
    rover.mark(room, S.OCCUPIED)
    # and a wall drawn 3.5 m north of the room's (the rover's SLAM pose jumped there)
    ghost = room[np.isclose(room[:, 1], 8.0)] + np.array([0.0, 3.5])
    rover.mark(ghost, S.OCCUPIED)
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
    # slam_toolbox's nodes: node 2 (t 1.9) was at (5, 4) when added; a loop closure later moved
    # it 0.4 m west (the last pose graph). Node 3 came after the closure: not in that graph.
    nodes = {1: (0.9, (5.0, 4.0, 0.0)), 2: (1.9, (5.0, 4.0, 0.0)), 3: (2.9, (5.0, 4.0, 0.0))}
    graph = {1: (5.0, 4.0, 0.0), 2: (4.6, 4.0, 0.0)}
    monkeypatch.setattr(SM, "read_recording", lambda bag: {
        "keyframes": frames, "nodes": nodes, "graph": graph, "graphs": 1})
    # Gazebo's truth: the second keyframe's points lie 0.4 m east of the walls, so the drone was
    # truly 0.4 m west of its pose (4.6, 4); the correction moves it there
    (tmp_path / "drone_truth.csv").write_text(
        "t,true_x,true_y,true_yaw,amcl_x,amcl_y,amcl_yaw,error_m\n"
        "1.0,5,4,0,5,4,0,0\n2.0,4.6,4,0,5,4,0,0.4\n3.0,5,4,0,5,4,0,0\n4.0,5,4,0,5,4,0,0\n"
        "4.1,9,9,0,9,9,0,0\n")                    # the drone moved on: not the keyframe's error
    lines = SM.build(str(tmp_path), height_m=2.0, log=lambda *_: None)
    text = "\n".join(lines)
    assert "drone keyframes 4, SLAM nodes 3, pose graphs 1" in text
    assert "largest 0.40 m, turn largest 0.0 deg" in text      # only the second keyframe moved
    spread = text.split("5 to 95 %: ")[1].split()
    low, high = float(spread[0]), float(spread[2])
    assert abs(low + 0.2) < 0.03 and abs(high - 0.1) < 0.03    # the 0.3 m drift is reported
    truth = text.split("before the correction median ")[1]
    assert "made worse by more than 0.2 m: 0" in truth
    assert "largest 0.40 m; after" in truth                    # the second keyframe's 0.4 m
    assert float(truth.split("after: median ")[1].split()[0]) < 0.05
    assert "(applied)" in text
    assert "1 failed and LEFT OUT" in text and "x 0..10 y 10..20" in text
    out = S.read_map(str(survey / "shared" / "rover_map.yaml"))
    near_pump = np.array([[x, 3.5] for x in np.arange(5.9, 6.15, 0.05)])
    assert (out.lookup(near_pump) == S.OCCUPIED).any()                 # the pump
    assert out.lookup(np.array([[3.0, 2.0]]))[0] == S.FREE             # floor the drone saw
    assert (out.lookup(ghost[ghost[:, 0] < 9.5]) != S.OCCUPIED).all()  # the wall drawn off
    occ = out.centres(out.data == S.OCCUPIED)
    in_open = ((occ[:, 0] > 1.0) & (occ[:, 0] < 5.5) & (occ[:, 1] > 0.6) & (occ[:, 1] < 2.5))
    assert not in_open.any()                                    # the high keyframes' floor
    corr = (survey / "shared" / "corrections.csv").read_text().splitlines()
    assert corr[0] == "t,tx,ty,th,node" and len(corr) == 4
    assert abs(float(corr[2].split(",")[1]) + 0.4) < 1e-6      # node 2
    assert float(corr[3].split(",")[1]) == 0.0                 # node 3: after the closure
    v = np.load(survey / "shared" / "voxels.npz")
    assert len(v["keys"]) > 100


def test_match_far_from_the_origin_turns_about_the_centre():
    # SLAM was up to 13 deg off at x 30 to 40 m. A turn about the map's origin is metres of
    # (tx, ty) there; with the centre at the sensor the match still finds it.
    g, pts = room_grid()
    far = S.Grid(g.data.copy(), g.res, (29.0, -1.0))           # the same room at x 30..40
    rng = np.random.default_rng(3)
    truth = pts[rng.choice(len(pts), 1500, replace=False)] + np.array([30.0, 0.0])
    drone = (35.0, 4.0)
    th = math.radians(8)
    c, s = math.cos(th), math.sin(th)
    rel = truth - drone
    wrong = np.column_stack([drone[0] + c * rel[:, 0] - s * rel[:, 1] + 0.3,
                             drone[1] + s * rel[:, 0] + c * rel[:, 1] + 0.2])
    motion, _, share = S.MapMatcher(far).match(wrong, centre=(drone[0] + 0.3, drone[1] + 0.2))
    assert share > 0.8 and math.hypot(motion[0], motion[1]) > 3.0
    fixed = S.transform(wrong, motion)
    assert np.median(np.hypot(*(fixed - truth).T)) < 0.05


def test_keyframes_move_as_slam_moved_its_nodes():
    # the keyframe's pose was made with the TF map -> odom of the last SLAM node before it; when
    # a loop closure moves that node, the same motion moves the keyframe
    from screening import assets as geo
    from screening import shared_map as SM
    online = (30.0, 5.0, math.radians(20))
    final = (30.6, 4.2, math.radians(27))                       # 1.0 m and 7 deg later
    rows = SM.node_corrections({7: (10.0, online), 8: (11.0, (31.0, 5.0, 0.0))},
                               {7: final})
    assert [r[2] for r in rows] == [7, 8]
    m = rows[0][1]
    moved = S.transform(np.array([online[:2]]), m)[0]
    assert np.allclose(moved, final[:2]) and abs(m[2] - math.radians(7)) < 1e-9
    assert rows[1][1] == (0.0, 0.0, 0.0)                       # after the last loop closure
    # a keyframe 0.5 m ahead of node 7, between nodes 7 and 8: as the drone moved under the
    # same map -> odom, its true pose is 0.5 m ahead of node 7's final pose
    ahead = (online[0] + 0.5 * math.cos(online[2]), online[1] + 0.5 * math.sin(online[2]))
    held = geo.correction_at(rows, 10.6)
    assert held == m
    want = (final[0] + 0.5 * math.cos(final[2]), final[1] + 0.5 * math.sin(final[2]))
    assert np.allclose(S.transform(np.array([ahead]), held)[0], want)
    assert geo.correction_at(rows, 9.0) == m                    # before the first node
    assert geo.correction_at(rows, 11.0) == (0.0, 0.0, 0.0)


def test_a_part_of_the_rover_map_drawn_off_is_left_out():
    # run 20261208_152130: the rover's SLAM jumped 2.2 m; 3 % of its walls were drawn again,
    # 1 to 2 m off, and the whole map's median stayed 0.05 m. Square by square it shows.
    g, pts = room_grid()
    matcher = S.MapMatcher(g)
    ghost = pts[np.isclose(pts[:, 1], 8.0)] + np.array([0.0, 1.5])   # the north wall again
    both = np.vstack([pts, ghost])
    assert S.agreement(both, matcher)[0] < 0.05                # the whole map looks good
    squares = S.check_squares(both, pts, matcher, size_m=3.0)
    off = sorted(k for k, v in squares.items() if v[0] == "off")
    assert off == [(0.0, 9.0), (3.0, 9.0), (6.0, 9.0), (9.0, 9.0)]
    assert all(squares[k][2] == 0.0 for k in off)
    assert not any(v[0] == "off" for v in S.check_squares(pts, pts, matcher, 3.0).values())
    # the rover's data there is left out, the rest is kept
    rover = S.Grid(np.full((260, 240), S.FREE, dtype=np.int8), 0.05, (-1.0, -1.0))
    rover.mark(both, S.OCCUPIED)
    cut = S.without_squares(rover, off, size_m=3.0)
    assert (cut.lookup(ghost) == S.UNKNOWN).all()
    assert (cut.lookup(pts[pts[:, 1] < 8.5]) == S.OCCUPIED).all()
    assert cut.lookup(np.array([[4.0, 4.0]]))[0] == S.FREE


def test_rover_walls_where_the_drone_saw_nothing_are_kept():
    # the rover sees under things; where the drone has no wall at all, nothing can be compared
    g, pts = room_grid()
    matcher = S.MapMatcher(g)
    far = pts[np.isclose(pts[:, 1], 0.0)] + np.array([0.0, 30.0])    # 30 m north of the room
    squares = S.check_squares(np.vstack([pts, far]), pts, matcher, size_m=10.0)
    assert squares[(0.0, 30.0)][0] == "not checked"
    assert squares[(0.0, 0.0)][0] == "ok"


def _seen_from(walls, pose, reach_m=8.0):
    """The wall points within reach of pose, in the rover's base frame (a scan stand-in)."""
    near = walls[np.hypot(*(walls - np.array(pose[:2])).T) <= reach_m]
    c, s = math.cos(-pose[2]), math.sin(-pose[2])
    rel = near - np.array(pose[:2])
    return np.stack([c * rel[:, 0] - s * rel[:, 1], s * rel[:, 0] + c * rel[:, 1]], axis=1)


def test_the_rover_finds_its_place_when_its_slam_pose_is_off():
    # check 2, run 20261208_152130: the SLAM pose was 2.2 m off; the scan shows where it is
    from screening import start_place as SP
    g, pts = room_grid()
    matcher = S.MapMatcher(g)
    true = (3.0, 4.0, 0.1)
    scan = _seen_from(pts, true)
    moved = SP.place_scan(scan, matcher, (3.0, 6.2, 0.1))
    assert moved["status"] == "moved" and moved["share"] > 0.8 and moved["guess_share"] < 0.5
    assert math.hypot(moved["pose"][0] - 3.0, moved["pose"][1] - 4.0) < 0.05
    assert abs(moved["pose"][2] - 0.1) < math.radians(1)
    kept = SP.place_scan(scan, matcher, (3.05, 3.95, 0.12))     # SLAM right: kept, refined
    assert kept["status"] == "kept" and kept["moved_m"] < 0.1
    noise = np.random.default_rng(4).uniform(-4, 4, (300, 2))  # a scan that fits nowhere
    assert SP.place_scan(noise, matcher, true)["status"] == "no fit"


def test_the_rover_keeps_its_slam_pose_where_places_look_alike():
    # a long aisle: every place along it fits the scan as well; moving would be a guess
    from screening import start_place as SP
    walls = np.array([(x, y) for x in np.arange(0, 40, 0.025) for y in (0.0, 3.0)])
    g = S.Grid(np.full((100, 840), S.FREE, dtype=np.int8), 0.05, (-1.0, -1.0))
    g.mark(walls, S.OCCUPIED)
    scan = _seen_from(walls, (20.0, 1.5, 0.0), reach_m=5.0)
    result = SP.place_scan(scan, S.MapMatcher(g), (22.0, 1.5, 0.0))
    assert result["status"] == "kept"
    assert abs(result["pose"][0] - 22.0) < 0.5
