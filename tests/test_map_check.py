"""./run mapcheck (scripts/map_check.py): a saved map against the true warehouse."""
import math

import numpy as np

import map_check

RES = 0.05
DOCK = (3.0, 10.0)


def write_map(tmp_path, name, move=lambda x, y: (x, y)):
    """A map.yaml + PGM made from the true solids' outlines, in the frame of a drone that started
    on DOCK; `move` changes the world points first (a made-up error)."""
    rects = map_check.true_rects(2.0)
    xs, ys = [], []
    for x0, y0, x1, y1 in rects:
        for x in np.arange(x0, x1 + 1e-9, RES):
            xs += [x, x]
            ys += [y0, y1]
        for y in np.arange(y0, y1 + 1e-9, RES):
            xs += [x0, x1]
            ys += [y, y]
    wx, wy = move(np.array(xs), np.array(ys))
    mx, my = wx - DOCK[0], wy - DOCK[1]
    ox, oy = -10.0, -16.0
    w, h = int(60 / RES), int(50 / RES)
    img = np.full((h, w), 254, np.uint8)
    col = ((mx - ox) / RES).astype(int)
    row = h - 1 - ((my - oy) / RES).astype(int)
    img[row, col] = 0
    (tmp_path / f"{name}.pgm").write_bytes(b"P5\n%d %d\n255\n" % (w, h) + img.tobytes())
    path = tmp_path / f"{name}.yaml"
    path.write_text(f"image: {name}.pgm\nresolution: {RES}\norigin: [{ox}, {oy}, 0.0]\n"
                    "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")
    return str(path)


def run(path):
    result = map_check.check(path, DOCK, 0.0, 2.0)
    return result, map_check.verdict(result)


def test_a_true_map_is_good(tmp_path):
    result, verdict = run(write_map(tmp_path, "good"))
    assert verdict.startswith("GOOD")
    assert result["as_saved"]["good_share"] > 0.95


def test_a_shifted_map_is_found_and_measured(tmp_path):
    result, verdict = run(write_map(tmp_path, "shift", lambda x, y: (x + 0.6, y - 0.4)))
    assert verdict.startswith("SHIFTED")
    f = result["fit"]
    assert math.hypot(f["dx_m"] + 0.6, f["dy_m"] - 0.4) < 0.15


def test_a_bent_map_shows_where(tmp_path):
    result, verdict = run(write_map(tmp_path, "bent",
                                    lambda x, y: (x, np.where(x > 20, y + 1.5, y))))
    assert verdict.startswith("BENT")
    off = [r for r in result["regions"] if r[3] > 0.3]
    assert off and all(r[0] >= 20 for r in off)


def test_the_slice_cuts_racks_but_not_the_docks():
    rects = map_check.true_rects(2.0)
    assert any(abs(r[0] - 8.1) < 1e-9 and abs(r[2] - 9.2) < 1e-9 for r in rects)   # rack RA
    assert not any(abs((r[2] - r[0]) - 1.5) < 1e-9 and abs((r[3] - r[1]) - 1.5) < 1e-9
                   for r in rects)


def test_a_small_offset_with_one_local_error_is_good(tmp_path):
    def move(x, y):
        x = x + 0.1
        return np.where((x > 30) & (y > 20), x + 0.4, x), y
    result, verdict = run(write_map(tmp_path, "local", move))
    assert verdict.startswith("GOOD") and "local error" in verdict


def test_no_argument_takes_the_newest_run_whatever_its_warehouse(tmp_path):
    run = tmp_path / "20261216_152127"
    (run / "survey").mkdir(parents=True)
    (run / "survey" / "map.yaml").write_text("image: map.pgm\n")
    (run / "warehouse.txt").write_text("gen1\n")
    (tmp_path / "latest").symlink_to(run)
    assert map_check.resolve_map(None, str(tmp_path)) == str(run / "survey" / "map.yaml")
