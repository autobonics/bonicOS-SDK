"""Sensors & telemetry (API.md §8).

Telemetry is pushed continuously by the server and cached by the transport;
every getter here is non-blocking and returns the latest cached value.
Use ``wait_for_update()`` to pace a loop to the real sensor rate instead of
spinning (API.md §8 "Recommended loop pattern").
"""

from __future__ import annotations

import math
import time
from typing import TYPE_CHECKING, Any, Dict, Iterable, List, Optional, Tuple, Union

from .. import protocol
from ..exceptions import SensorUnavailable
from ._base import ControllerBase

if TYPE_CHECKING:
    from ..robot import BonicBot

Position = Union[Tuple[float, float], Dict[str, float]]


class SensorsController(ControllerBase):
    def __init__(self, robot: "BonicBot") -> None:
        super().__init__(robot)
        self._traveled_baseline: Optional[Tuple[float, float]] = None
        #: Whether this SDK session has asked the robot to publish scans, so
        #: get_scan() only sends the command once rather than on every read.
        #: Cleared by set_scan_enabled(False), so the next read asks again
        #: instead of serving the last scan before the stream stopped.
        self._scan_requested = False
        #: The newest scan get_distance() has seen, and when it first saw it:
        #: a scan still newest after SCAN_STALE_S is from a stream that has
        #: stopped, and measuring with it would answer for where the robot
        #: used to be.
        self._seen_scan: Optional[Dict[str, Any]] = None
        self._seen_scan_at = 0.0

    def get_position(self) -> Dict[str, float]:
        event = self._latest(protocol.EVENT_POSE)
        if not event:
            return {"x": 0.0, "y": 0.0, "theta": 0.0}
        return {
            "x": event.get("x", 0.0),
            "y": event.get("y", 0.0),
            "theta": event.get("theta", 0.0),
        }

    def get_x(self) -> float:
        return self.get_position()["x"]

    def get_y(self) -> float:
        return self.get_position()["y"]

    def get_heading(self) -> float:
        return math.degrees(self.get_position()["theta"])

    def get_battery(self) -> float:
        """State of charge, in percent (0-100).

        A robot's ROS bridge reports ``soc`` as a 0-1 fraction (ROS
        ``BatteryState.percentage``; an A2 Pro said 0.74 on 2026-12-13) while
        the simulator and the mock report percent, so a fraction is scaled
        here — the same rule robot_app's auto-dock uses.
        """
        event = self._latest(protocol.EVENT_BATTERY)
        if not event:
            return 0.0
        soc = float(event.get("soc", 0.0))
        return soc * 100.0 if 0.0 < soc <= 1.0 else soc

    def get_imu(self) -> Dict[str, float]:
        event = self._latest(protocol.EVENT_IMU)
        if not event:
            return {"ax": 0.0, "ay": 0.0, "az": 0.0, "gx": 0.0, "gy": 0.0, "gz": 0.0}
        return {k: event.get(k, 0.0) for k in ("ax", "ay", "az", "gx", "gy", "gz")}

    def get_distance_traveled(self, start: Optional[Position] = None) -> float:
        """Odometry-derived distance from ``start`` (default: first odom seen)."""
        event = self._latest(protocol.EVENT_ODOM)
        if not event:
            return 0.0
        current = (event.get("x", 0.0), event.get("y", 0.0))
        if start is not None:
            if isinstance(start, dict):
                origin = (start.get("x", 0.0), start.get("y", 0.0))
            else:
                origin = (start[0], start[1])
        else:
            if self._traveled_baseline is None:
                self._traveled_baseline = current
            origin = self._traveled_baseline
        return math.hypot(current[0] - origin[0], current[1] - origin[1])

    def wait_for_update(self, timeout: float = 1.0) -> bool:
        return self._transport.wait_for_update(timeout)

    def wait_for_data(self, timeout: float = 5.0) -> bool:
        """Block until the first telemetry frame arrives after connect."""
        deadline = time.monotonic() + timeout
        if self._transport.read_telemetry():
            return True
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return False
            self._transport.wait_for_update(min(remaining, 1.0))
            if self._transport.read_telemetry():
                return True

    def subscribe(self, events: Iterable[str]) -> bool:
        self._command({"type": protocol.CMD_SUBSCRIBE, "events": list(events)})
        return True

    # --- laser scan (on-demand) --------------------------------------------

    def set_scan_enabled(self, enabled: bool = True) -> bool:
        """Ask the robot to start (or stop) publishing laser scans.

        Scan is the one telemetry topic that is **off by default**: 10 Hz of
        ~1000 ranges, each frame costing a TF lookup and a downsample, is not
        worth carrying for an overlay nobody has open. The robot reconciles
        the subscription across all connected clients, so turning it off here
        only stops it if no one else wants it — and disconnecting counts as
        turning it off, so a script that forgets doesn't leak.
        """
        self._command(
            {"type": protocol.CMD_SET_SCAN_ENABLED, "enabled": bool(enabled)}
        )
        self._scan_requested = bool(enabled)
        return True

    def get_scan(self) -> Optional[Dict[str, Any]]:
        """Latest laser scan, or ``None`` if none has arrived yet.

        ``{"origin": {"x", "y", "theta"}, "angle_min", "angle_increment",
        "range_min", "range_max", "ranges": [...], "frame"}`` — placed in a
        world frame (see ``frame`` below), with ``origin`` the scanner's own
        pose there.
        ``angle_increment`` is the effective step after downsampling, so point
        *i* is at ``angle_min + i * angle_increment`` without knowing the
        stride. ``None`` entries in ``ranges`` are "no return" readings.

        Enables the stream on first call (like ``camera.get_frame``), so
        expect ``None`` for the first frame or two while it starts. It also
        stays ``None`` when the robot has no laser, or its base stack is not
        running.

        ``frame`` says which world frame ``origin`` is in: ``"map"`` while a
        map is loaded, ``"odom"`` otherwise (a robot without a map still
        scans; odom drifts and has nothing to do with any saved map). A robot
        from before the odom fallback leaves ``frame`` out and only scans
        once localized, so a missing ``frame`` means ``"map"``.
        """
        if not self._scan_requested:
            self.set_scan_enabled(True)
        return self._latest(protocol.EVENT_SCAN)

    def get_scan_points(self) -> List[Tuple[float, float]]:
        """``get_scan()`` flattened to map-frame ``(x, y)`` points. The
        convenient form for plotting, or for "is anything in front of me".

        Drops everything that isn't a real measurement: ``None`` ("no return"
        — inf/NaN, which JSON can't carry), and readings outside
        ``range_min``/``range_max``. Out-of-band values are not measurements
        either, and keeping them draws a ring of noise at the sensor's limit
        that looks exactly like a wall.

        Rays are relative to the LASER frame, not the robot's — on A2 the lidar
        sits forward of the chassis and mounted rotated 180 degrees — so points
        are placed from ``scan["origin"]`` (the sensor's own map-frame pose,
        which the robot resolves via TF). Using the robot's pose instead
        mirrors the whole scan through the robot.
        """
        scan = self.get_scan()
        if not scan:
            return []
        origin = scan.get("origin", {})
        ox, oy = origin.get("x", 0.0), origin.get("y", 0.0)
        base = origin.get("theta", 0.0) + scan.get("angle_min", 0.0)
        step = scan.get("angle_increment", 0.0)
        near = scan.get("range_min", 0.0)
        far = scan.get("range_max", float("inf"))
        points = []
        for i, distance in enumerate(scan.get("ranges", [])):
            if distance is None or distance < near or distance > far:
                continue
            angle = base + i * step
            points.append(
                (ox + distance * math.cos(angle), oy + distance * math.sin(angle))
            )
        return points

    #: How long ``get_distance()`` waits for a scan before giving up. A robot
    #: sends one about every 0.1 s once asked.
    DISTANCE_FIRST_SCAN_TIMEOUT_S = 1.0
    #: A scan that is still the newest after this long is from a stream that
    #: has stopped (ten times the robot's scan period).
    SCAN_STALE_S = 1.0

    def _fresh_scan(self) -> Optional[Dict[str, Any]]:
        scan = self.get_scan()
        if scan is None:
            return None
        now = time.monotonic()
        if scan is not self._seen_scan:
            self._seen_scan, self._seen_scan_at = scan, now
        return scan if now - self._seen_scan_at <= self.SCAN_STALE_S else None

    def get_distance(self, angle: float = 0.0, width: float = 10.0) -> float:
        """Distance in metres to the nearest thing the lidar sees in one
        direction, or ``math.inf`` if it sees nothing there.

        ``angle`` is in degrees from straight ahead of the robot: 0 is ahead,
        90 to its left, -90 to its right, 180 behind (the same sign as
        ``rotate_angle``). ``width`` is how wide a slice to look at, in
        degrees: the nearest reading within ``width / 2`` either side of
        ``angle`` counts, since one ray alone is noisy and can miss a thin
        object. The distance is measured from the robot's centre, not the
        lidar or its bumper.

        Nothing in range (about 12 m) that way is ``math.inf`` rather than
        ``None``, so ``while robot.get_distance() > 0.5:`` keeps working in
        open space instead of failing on a comparison with ``None``. Something
        too near the lidar to measure well still counts, so a blocked
        direction never reads as clear. Where the robot's own body hides
        everything in the slice — behind an A2, roughly 145 to 200 degrees —
        it raises :class:`~bonicos.SensorUnavailable` rather than guess.

        The first call turns the scan stream on and waits up to a second for
        a scan; so does a call after the stream has stopped. Raises
        :class:`~bonicos.SensorUnavailable` if none comes (no lidar, or the
        base stack is not running), the robot has no pose to measure from,
        or its own body blocks that way.

        Rays come in relative to the LIDAR, which on A2 sits 0.103 m forward
        of the centre and is mounted backwards. Rather than knowing every
        mount, each reading is placed in the world from the scan's own origin
        and then measured from the robot's pose in the same frame (``pose``
        for a map-frame scan, ``odom`` for an odom-frame one). Mixing the two
        frames would turn every answer by however far odom has drifted.
        """
        # Both a fresh scan and the robot's pose in the scan's frame. Right
        # after connecting the first scan can beat the first odom message (an
        # A2 Pro did, 2026-12-16), so a missing pose is waited for too.
        deadline: Optional[float] = None
        while True:
            scan = self._fresh_scan()
            frame = (scan.get("frame") or "map") if scan is not None else "map"
            robot_pose = (
                self._latest(protocol.EVENT_ODOM if frame == "odom" else protocol.EVENT_POSE)
                if scan is not None else None
            )
            if robot_pose:
                break
            now = time.monotonic()
            if deadline is None:
                deadline = now + self.DISTANCE_FIRST_SCAN_TIMEOUT_S
            remaining = deadline - now
            if remaining <= 0:
                if scan is None:
                    raise SensorUnavailable(
                        "no lidar scan arrived — is the robot's base stack "
                        "running, and does it have a lidar?"
                    )
                raise SensorUnavailable(
                    "the lidar scan is in the %s frame but the robot has no %s "
                    "pose to measure it from" % (frame, frame)
                )
            self._transport.wait_for_update(min(remaining, 0.2))
        rx, ry = robot_pose.get("x", 0.0), robot_pose.get("y", 0.0)
        heading = robot_pose.get("theta", 0.0)
        aim = heading + math.radians(float(angle))
        half_width = math.radians(max(float(width), 0.0)) / 2.0

        # Not get_scan_points(): it drops readings under range_min, which is
        # right for a plot but wrong here. Under range_min means something is
        # there, too near to measure well, and it is one of two things:
        #  - an obstacle pressed against the lidar: it counts, or a blocked
        #    way would read as clear;
        #  - the robot's own body. An A2's lidar sits 0.103 m forward and
        #    reads its body 4-13 cm away across its rear (measured
        #    2026-12-16). Those points land just ahead of the centre, so
        #    counting them would put an obstacle 5 cm in front of every robot.
        # A ray pointing back toward the robot's centre is its body: it is
        # never a distance, and the way it points is blind.
        origin = scan.get("origin", {})
        ox, oy = origin.get("x", 0.0), origin.get("y", 0.0)
        to_centre_x, to_centre_y = rx - ox, ry - oy
        offset = math.hypot(to_centre_x, to_centre_y)
        base = origin.get("theta", 0.0) + scan.get("angle_min", 0.0)
        step = scan.get("angle_increment", 0.0)
        near = scan.get("range_min", 0.0)
        far = scan.get("range_max", math.inf)

        def in_slice(bearing: float) -> bool:
            off = bearing - aim
            return abs(math.atan2(math.sin(off), math.cos(off))) <= half_width

        best = math.inf
        blind = False
        for i, reading in enumerate(scan.get("ranges", [])):
            if reading is None or reading <= 0 or reading > far:
                continue
            ray = base + i * step
            cx, cy = math.cos(ray), math.sin(ray)
            if reading < near and offset > 0.01 and cx * to_centre_x + cy * to_centre_y > 0:
                # Past the body the ray carries on the way it points, so
                # that is the bearing it leaves unseen.
                blind = blind or in_slice(ray)
                continue
            dx, dy = ox + reading * cx - rx, oy + reading * cy - ry
            if in_slice(math.atan2(dy, dx)):
                best = min(best, math.hypot(dx, dy))
        if math.isfinite(best):
            return round(best, 3)
        if blind:
            raise SensorUnavailable(
                "the lidar can't see at %g degrees: the robot's own body is in "
                "its way (an A2's lidar can't see behind the robot)" % angle
            )
        return math.inf
