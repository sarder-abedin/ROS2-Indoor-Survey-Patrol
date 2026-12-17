from survey_patrol.readiness import CHECKS, Readiness


def feed(r, name, start, hz, seconds):
    t = start
    while t <= start + seconds:
        r.message(name, t)
        t += 1.0 / hz


def test_everything_up_once_links_and_rates_are_in():
    r = Readiness(start=0.0, rate_window_s=2.0)
    for name, _, _, _, kind, _ in CHECKS:
        if kind == "link":
            r.link(name, True, 0.1)
        else:
            feed(r, name, 0.0, 10.0, 2.0)
    r.tick(2.5)
    lines = r.take_lines()
    assert "drone: link to PX4 up" in lines
    assert any(ln.startswith("drone: 3D lidar at 10.0 Hz") for ln in lines)
    assert lines[-1].startswith("everything is up: 9 of 9")
    assert "rover: IMU arriving (/rover/imu/data)" in lines
    assert r.all_up and r.waiting_for() == []


def test_slow_lidar_is_named():
    r = Readiness(start=0.0, rate_window_s=2.0)
    feed(r, "drone_points", 0.0, 2.0, 2.0)
    r.tick(3.0)
    assert any("3D lidar SLOW" in ln for ln in r.take_lines())


def test_timeout_names_what_is_missing_once():
    r = Readiness(start=0.0, timeout_s=10.0)
    r.link("drone_link", True, 1.0)
    r.tick(10.0)
    lines = r.take_lines()
    assert not any("drone: still no link" in ln for ln in lines)
    assert any("rover: still no IMU" in ln and "rover tab" in ln for ln in lines)
    r.tick(11.0)
    assert r.take_lines() == []


def test_link_lost_and_back():
    r = Readiness()
    r.link("drone_link", True, 0)
    r.link("drone_link", False, 1)
    r.link("drone_link", True, 2)
    assert r.take_lines() == ["drone: link to PX4 up",
                              "drone: link to PX4 LOST (look at the drone tab)",
                              "drone: link to PX4 back"]


def test_rover_state_lines_hide_nav2s_stops_and_starts():
    from survey_patrol.readiness import ROVER_STATES, RoverStateLines
    lines = RoverStateLines(hold_s=3.0)
    assert lines.update("waiting", 0.0) == ROVER_STATES["waiting"]
    assert lines.update("ready", 1.0) == ROVER_STATES["ready"]          # the help line, at once
    # run 20261207_112007: ready / driving every second next to a pump
    t = 2.0
    for state in ("driving", "ready") * 5:
        assert lines.update(state, t) is None
        assert lines.tick(t + 0.9) is None
        t += 1.0
    assert lines.update("driving", t) is None
    assert lines.tick(t + 3.0) == ROVER_STATES["driving"]               # held: said once
    assert lines.tick(t + 9.0) is None
    assert lines.update("ready", t + 10.0) is None
    assert lines.tick(t + 13.0) == "stopped (waiting for the next goal)"
    assert lines.update("waiting", t + 14.0) == ROVER_STATES["waiting"]   # at once
