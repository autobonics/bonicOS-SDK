"""``get_distance(angle)`` and the simulator's lidar.

The mock tests feed hand-made scans to check the maths: which pose a scan is
measured from, the slice width, and the "nothing there" answers. The sim
tests run the real simulated lidar against walls, with A2's backwards mount,
so the whole path a program takes in the Studio simulator is covered.
"""

from __future__ import annotations

import math
import time

import pytest

from bonicos import SensorUnavailable, protocol
from bonicos.controllers.sensors import SensorsController
from bonicos.transports.sim import SimTransport
from tests.conftest import FakeRobot

A2_LIDAR = {"x": 0.103, "y": 0.0, "yaw": math.pi}


def _scan(origin, ranges, *, frame=None, angle_min=0.0, step=math.radians(1)):
    scan = {
        "origin": origin,
        "angle_min": angle_min,
        "angle_increment": step,
        "range_min": 0.05,
        "range_max": 12.0,
        "ranges": ranges,
    }
    if frame is not None:
        scan["frame"] = frame
    return scan


def _one_ray(n_rays: int, index: int, distance: float):
    ranges = [None] * n_rays
    ranges[index] = distance
    return ranges


# --- the maths, on hand-made scans --------------------------------------------


def test_odom_frame_scan_is_measured_from_the_odom_pose(robot, transport) -> None:
    """With no map the scan is in odom, and the map pose can be anywhere —
    using it would turn and shift every answer."""
    transport.set_telemetry(protocol.EVENT_POSE, {"x": 50.0, "y": -7.0, "theta": 2.0})
    transport.set_telemetry(protocol.EVENT_ODOM, {"x": 1.0, "y": 1.0, "theta": 0.0})
    # Lidar at the robot's centre, facing forward; ray 0 hits 1.5 m ahead.
    transport.set_telemetry(
        protocol.EVENT_SCAN,
        _scan({"x": 1.0, "y": 1.0, "theta": 0.0}, _one_ray(360, 0, 1.5), frame="odom"),
    )
    assert robot.sensors.get_distance(0) == pytest.approx(1.5)
    assert robot.sensors.get_distance(90) == math.inf


def test_scan_without_a_frame_is_a_map_scan(robot, transport) -> None:
    """A robot from before the odom fallback sends no `frame`, and only
    scans once localized — so the map pose is the right one."""
    transport.set_telemetry(protocol.EVENT_POSE, {"x": 0.0, "y": 0.0, "theta": 0.0})
    transport.set_telemetry(protocol.EVENT_ODOM, {"x": 9.0, "y": 9.0, "theta": 1.0})
    transport.set_telemetry(
        protocol.EVENT_SCAN, _scan({"x": 0.0, "y": 0.0, "theta": 0.0}, _one_ray(360, 90, 2.0))
    )
    assert robot.sensors.get_distance(90) == pytest.approx(2.0)


def test_backwards_lidar_ahead_of_the_centre(robot, transport) -> None:
    """A2: the lidar sits 0.103 m forward, turned 180 degrees, so its ray 0
    points BEHIND the robot. A reading 1 m ahead of the lidar is 1.103 m
    ahead of the centre."""
    transport.set_telemetry(protocol.EVENT_ODOM, {"x": 0.0, "y": 0.0, "theta": math.pi / 2})
    # Robot faces +y; the lidar is 0.103 m up y, facing -y.
    origin = {"x": 0.0, "y": 0.103, "theta": -math.pi / 2}
    # Ray 180 in the lidar's frame points the way the robot faces.
    transport.set_telemetry(
        protocol.EVENT_SCAN, _scan(origin, _one_ray(360, 180, 1.0), frame="odom")
    )
    assert robot.sensors.get_distance(0) == pytest.approx(1.103)
    assert robot.sensors.get_distance(180) == math.inf


def test_width_picks_the_nearest_reading_in_the_slice(robot, transport) -> None:
    transport.set_telemetry(protocol.EVENT_ODOM, {"x": 0.0, "y": 0.0, "theta": 0.0})
    ranges = [None] * 360
    ranges[0] = 3.0  # straight ahead
    ranges[4] = 1.0  # 4 degrees left
    ranges[358] = 2.0  # 2 degrees right
    transport.set_telemetry(
        protocol.EVENT_SCAN, _scan({"x": 0.0, "y": 0.0, "theta": 0.0}, ranges, frame="odom")
    )
    assert robot.sensors.get_distance(0, width=10) == pytest.approx(1.0)
    assert robot.sensors.get_distance(0, width=6) == pytest.approx(2.0)
    assert robot.sensors.get_distance(0, width=0) == pytest.approx(3.0)


def test_angles_wrap_round(robot, transport) -> None:
    """-90 and 270 are the same direction, and a slice across 180 works."""
    transport.set_telemetry(protocol.EVENT_ODOM, {"x": 0.0, "y": 0.0, "theta": 0.0})
    ranges = [None] * 360
    ranges[270] = 0.8  # right
    ranges[178] = 1.2  # just left of straight behind
    ranges[183] = 1.1  # just right of it
    transport.set_telemetry(
        protocol.EVENT_SCAN, _scan({"x": 0.0, "y": 0.0, "theta": 0.0}, ranges, frame="odom")
    )
    assert robot.sensors.get_distance(-90) == pytest.approx(0.8)
    assert robot.sensors.get_distance(270) == pytest.approx(0.8)
    assert robot.sensors.get_distance(180) == pytest.approx(1.1)
    assert robot.sensors.get_distance(-180) == pytest.approx(1.1)


def test_open_space_compares_without_failing(robot, transport) -> None:
    """Nothing in range is infinitely far, so the obvious loop keeps working
    where a None would raise TypeError on the comparison."""
    transport.set_telemetry(protocol.EVENT_ODOM, {"x": 0.0, "y": 0.0, "theta": 0.0})
    transport.set_telemetry(
        protocol.EVENT_SCAN, _scan({"x": 0.0, "y": 0.0, "theta": 0.0}, [None] * 360, frame="odom")
    )
    assert robot.sensors.get_distance() > 0.5


def test_no_scan_raises_after_a_short_wait(robot, transport, monkeypatch) -> None:
    monkeypatch.setattr(SensorsController, "DISTANCE_FIRST_SCAN_TIMEOUT_S", 0.05)
    transport.set_telemetry(protocol.EVENT_ODOM, {"x": 0.0, "y": 0.0, "theta": 0.0})
    with pytest.raises(SensorUnavailable, match="no lidar scan"):
        robot.sensors.get_distance()
    sent = [m for m in transport.sent if m["type"] == protocol.CMD_SET_SCAN_ENABLED]
    assert len(sent) == 1 and sent[0]["enabled"] is True


def test_no_pose_raises(robot, transport, monkeypatch) -> None:
    monkeypatch.setattr(SensorsController, "DISTANCE_FIRST_SCAN_TIMEOUT_S", 0.05)
    transport.set_telemetry(
        protocol.EVENT_SCAN,
        _scan({"x": 0.0, "y": 0.0, "theta": 0.0}, _one_ray(360, 0, 1.0), frame="odom"),
    )
    with pytest.raises(SensorUnavailable, match="odom"):
        robot.sensors.get_distance()


def test_waits_for_a_pose_that_comes_after_the_scan(robot, transport, monkeypatch) -> None:
    """Right after connecting, an A2 Pro's first scan beat its first odom."""
    transport.set_telemetry(
        protocol.EVENT_SCAN,
        _scan({"x": 0.0, "y": 0.0, "theta": 0.0}, _one_ray(360, 0, 1.0), frame="odom"),
    )
    real_wait = transport.wait_for_update

    def odom_arrives(timeout=1.0):
        transport.set_telemetry(protocol.EVENT_ODOM, {"x": 0.0, "y": 0.0, "theta": 0.0})
        return real_wait(0.01)

    monkeypatch.setattr(transport, "wait_for_update", odom_arrives)
    assert robot.sensors.get_distance() == pytest.approx(1.0)


def test_a_scan_from_a_stopped_stream_is_not_used(robot, transport, monkeypatch) -> None:
    """The last scan stays cached after the stream stops. Measuring with it
    would answer for where the robot was, so after SCAN_STALE_S it is not
    used and, with no new one coming, the call raises."""
    monkeypatch.setattr(SensorsController, "SCAN_STALE_S", 0.05)
    monkeypatch.setattr(SensorsController, "DISTANCE_FIRST_SCAN_TIMEOUT_S", 0.05)
    transport.set_telemetry(protocol.EVENT_ODOM, {"x": 0.0, "y": 0.0, "theta": 0.0})
    transport.set_telemetry(
        protocol.EVENT_SCAN,
        _scan({"x": 0.0, "y": 0.0, "theta": 0.0}, _one_ray(360, 0, 1.0), frame="odom"),
    )
    assert robot.sensors.get_distance() == pytest.approx(1.0)
    time.sleep(0.1)
    with pytest.raises(SensorUnavailable):
        robot.sensors.get_distance()
    # A new scan is used straight away.
    transport.set_telemetry(
        protocol.EVENT_SCAN,
        _scan({"x": 0.0, "y": 0.0, "theta": 0.0}, _one_ray(360, 0, 2.0), frame="odom"),
    )
    assert robot.sensors.get_distance() == pytest.approx(2.0)


def test_turning_the_scan_off_then_reading_asks_again(robot, transport) -> None:
    transport.set_telemetry(protocol.EVENT_SCAN, _scan({"x": 0, "y": 0, "theta": 0}, [1.0]))
    robot.sensors.get_scan()
    robot.sensors.set_scan_enabled(False)
    robot.sensors.get_scan()
    flags = [m["enabled"] for m in transport.sent if m["type"] == protocol.CMD_SET_SCAN_ENABLED]
    assert flags == [True, False, True]


# --- the simulated lidar -------------------------------------------------------


def _walls(east=None, north=None, west=None, south=None):
    """Thin walls whose near faces are the given distances from the origin."""
    walls = []
    if east is not None:
        walls.append({"x": east + 0.1, "y": 0.0, "sizeX": 0.2, "sizeY": 10.0})
    if west is not None:
        walls.append({"x": -west - 0.1, "y": 0.0, "sizeX": 0.2, "sizeY": 10.0})
    if north is not None:
        walls.append({"x": 0.0, "y": north + 0.1, "sizeX": 10.0, "sizeY": 0.2})
    if south is not None:
        walls.append({"x": 0.0, "y": -south - 0.1, "sizeX": 10.0, "sizeY": 0.2})
    return walls


@pytest.mark.parametrize("lidar", [None, A2_LIDAR], ids=["centre", "a2-mount"])
def test_sim_distances_to_walls(lidar) -> None:
    """The same room gives the same answers wherever the lidar is mounted —
    the mount is the SDK's problem, not the program's."""
    sim = SimTransport(obstacles=_walls(east=2.0, north=1.5, west=3.0), lidar=lidar)
    robot = FakeRobot(sim)
    assert robot.sensors.get_distance(0) == pytest.approx(2.0, abs=0.01)
    assert robot.sensors.get_distance(90) == pytest.approx(1.5, abs=0.01)
    assert robot.sensors.get_distance(180) == pytest.approx(3.0, abs=0.01)
    assert robot.sensors.get_distance(-90) == math.inf  # open side, nothing in 12 m


def test_sim_distance_follows_the_robot_turning() -> None:
    sim = SimTransport(obstacles=_walls(east=2.0, north=1.5), lidar=A2_LIDAR)
    robot = FakeRobot(sim)
    sim._theta = math.pi / 2  # facing north now
    sim.wait_for_update()
    sim._last_scan_at = None  # don't wait out the scan period in a test
    assert robot.sensors.get_distance(0) == pytest.approx(1.5, abs=0.01)
    assert robot.sensors.get_distance(-90) == pytest.approx(2.0, abs=0.01)


def test_sim_lidar_range_limits() -> None:
    sim = SimTransport(
        obstacles=_walls(east=2.0, north=0.5),
        lidar={"rangeMin": 0.6, "rangeMax": 1.5},
    )
    robot = FakeRobot(sim)
    assert robot.sensors.get_distance(0) == math.inf  # beyond range_max
    # Under range_min is too near to measure well, but something is there:
    # it must never read as clear.
    assert robot.sensors.get_distance(90) == pytest.approx(0.5, abs=0.01)
    # A plot of the scan still leaves it out.
    assert all(math.hypot(x, y) > 0.55 for x, y in robot.sensors.get_scan_points())


def test_too_near_to_measure_is_not_clear(robot, transport) -> None:
    """An obstacle pressed against the lidar reads under range_min. Dropping
    it, as get_scan_points() does, made the way ahead look open."""
    transport.set_telemetry(protocol.EVENT_ODOM, {"x": 0.0, "y": 0.0, "theta": 0.0})
    ranges = [None] * 360
    ranges[0] = 0.08  # range_min is 0.05 in _scan(); make it 0.15 below
    scan = _scan({"x": 0.0, "y": 0.0, "theta": 0.0}, ranges, frame="odom")
    scan["range_min"] = 0.15
    transport.set_telemetry(protocol.EVENT_SCAN, scan)
    assert robot.sensors.get_distance(0) == pytest.approx(0.08)


def test_sim_a2_cannot_see_through_its_own_body() -> None:
    """As measured on the test A2 Pro (2026-12-16): its body reads about
    5 cm from the lidar across the rear, so behind is blocked, not clear."""
    a2 = {**A2_LIDAR, "rangeMin": 0.15, "blocked": [{"from": -37, "to": 18, "range": 0.05}]}
    sim = SimTransport(obstacles=_walls(east=2.0), lidar=a2)
    robot = FakeRobot(sim)
    # The body reads 0.053 m AHEAD of the centre (5 cm behind a lidar that
    # is 10 cm forward); it must not become an obstacle in front.
    assert robot.sensors.get_distance(0) == pytest.approx(2.0, abs=0.01)
    with pytest.raises(SensorUnavailable, match="own body"):
        robot.sensors.get_distance(180)
    assert robot.sensors.get_distance(90) == math.inf  # the sides are open
    # A slice that reaches past the body's edge uses what it can see.
    sim2 = SimTransport(obstacles=_walls(east=2.0, west=1.0), lidar=a2)
    # Straight back is hidden, so the nearest point it sees on the wall 1 m
    # behind is off to one side, a little further than 1 m.
    assert 1.0 < FakeRobot(sim2).sensors.get_distance(180, width=120) < 1.15


def test_sim_scan_is_off_until_asked_for() -> None:
    sim = SimTransport(obstacles=_walls(east=2.0))
    sim.wait_for_update()
    assert protocol.EVENT_SCAN not in sim.read_telemetry()

    sim.send({"type": protocol.CMD_SET_SCAN_ENABLED, "enabled": True})
    first = sim.read_telemetry()[protocol.EVENT_SCAN]

    sim.send({"type": protocol.CMD_SET_SCAN_ENABLED, "enabled": False})
    sim._last_scan_at = None
    sim._x = -1.0  # moved, but nobody wants scans, so none is sent
    sim.wait_for_update()
    assert sim.read_telemetry()[protocol.EVENT_SCAN]["origin"] == first["origin"]


def test_sim_scan_matches_the_robot_wire_shape() -> None:
    sim = SimTransport(obstacles=_walls(east=2.0), lidar=A2_LIDAR)
    sim.send({"type": protocol.CMD_SET_SCAN_ENABLED, "enabled": True})
    scan = sim.read_telemetry()[protocol.EVENT_SCAN]
    assert set(scan) == {"type", "frame", "origin", "angle_min", "angle_increment",
                         "range_min", "range_max", "ranges"}
    assert scan["frame"] == "odom"
    assert len(scan["ranges"]) == 360
    assert scan["origin"]["x"] == pytest.approx(0.103)
    assert scan["origin"]["theta"] == pytest.approx(math.pi)

    sim.send({"type": protocol.CMD_ENTER_MAPPING_MODE})
    sim._last_scan_at = None
    sim.wait_for_update()
    assert sim.read_telemetry()[protocol.EVENT_SCAN]["frame"] == "map"


def test_simulated_robot_measures_with_the_flat_method() -> None:
    import bonicos
    from bonicos import BonicBot

    robot = BonicBot.simulated(obstacles=_walls(east=1.0), lidar=A2_LIDAR)
    try:
        assert robot.get_distance() == pytest.approx(1.0, abs=0.01)
        assert robot.get_distance(90) == math.inf
    finally:
        robot.close()
        bonicos.use_transport(None)


def test_sim_ray_hits_a_rotated_box() -> None:
    """A crate turned 45 degrees, its corner pointing at the robot."""
    half_diagonal = math.sqrt(2) * 0.25
    crate = {"x": 2.0 + half_diagonal, "y": 0.0, "sizeX": 0.5, "sizeY": 0.5,
             "theta": math.pi / 4}
    sim = SimTransport(obstacles=[crate])
    robot = FakeRobot(sim)
    assert robot.sensors.get_distance(0, width=2) == pytest.approx(2.0, abs=0.01)
