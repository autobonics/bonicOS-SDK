"""Closed-loop precise motion (API.md §3) — client-side, v1.

Ported from ``bonicbot-bridge/precisemotion.py``'s ``_drive_distance_internal``
/ ``_rotate_angle_internal`` (read odom -> compute error -> send ``drive`` ->
repeat, distance via Euclidean delta from a captured start pose, rotation via
signed-yaw-delta accumulation to dodge wraparound), but paced by
``transport.wait_for_update()`` instead of a fixed ``time.sleep()`` poll. The
on-robot cmd_vel deadman is the safety backstop for a stalled loop or dropped
link.
"""

from __future__ import annotations

import math
import queue
import threading
import time
from typing import TYPE_CHECKING, Iterable, Optional, Tuple

from .. import protocol
from ._base import ControllerBase

if TYPE_CHECKING:
    from ..robot import BonicBot


class PreciseMotionController(ControllerBase):
    # When a leg is done. It stops at the odom reading nearest the target:
    # once what is left is under half the last reading's step, the next one
    # would land further past than this one is short. A fixed "close enough"
    # band stops every leg short by about its width, and that adds up: with
    # the old 1 degree band, four turns left a square about 4 degrees off.
    # These floors only matter when the readings barely move.
    DISTANCE_TOLERANCE_M = 0.001
    ANGLE_TOLERANCE_DEG = 0.05
    # Over the last stretch the commanded speed falls in proportion to what is
    # left, down to a floor that a real base still moves at (below it the
    # motors stall and the leg would only end by timeout).
    DISTANCE_SLOWDOWN_M = 0.15
    ANGLE_SLOWDOWN_DEG = 15.0
    # Measured on an A2 Pro (2026-12-16): at 5 cm/s the base still rolled
    # about 2 cm on after the stop; at 3 cm/s it stops within 1-3 mm. Turns
    # were already within half a degree at 8 deg/s, and slower bought nothing.
    MIN_LINEAR_SPEED = 0.03  # m/s
    MIN_ANGULAR_SPEED_DEG = 8.0  # deg/s
    ODOM_WAIT_TIMEOUT_S = 5.0
    _UPDATE_POLL_TIMEOUT_S = 0.2

    def __init__(self, robot: "BonicBot") -> None:
        super().__init__(robot)
        self._queue: "queue.Queue[Tuple[str, float]]" = queue.Queue()
        self._queue_thread: Optional[threading.Thread] = None
        self._queue_done = threading.Event()
        self._queue_done.set()
        self._queue_cancel = threading.Event()
        self._queue_ok = True

    def drive_distance(
        self, meters: float, speed: float = 0.3, timeout: float = 30.0
    ) -> bool:
        odom = self._wait_for_odom(min(timeout, self.ODOM_WAIT_TIMEOUT_S))
        if odom is None:
            return False
        direction = 1.0 if meters >= 0 else -1.0
        target = abs(meters)
        start_x, start_y = odom["x"], odom["y"]
        remaining = target
        deadline = time.monotonic() + timeout
        motion = self._robot.motion
        try:
            while True:
                if time.monotonic() >= deadline or self._canceled():
                    return False
                odom = self._latest(protocol.EVENT_ODOM)
                if odom is not None:
                    traveled = math.hypot(odom["x"] - start_x, odom["y"] - start_y)
                    step = max(remaining - (target - traveled), 0.0)
                    remaining = target - traveled
                    if remaining <= max(self.DISTANCE_TOLERANCE_M, step / 2):
                        return True
                cmd_speed = self._approach_speed(
                    abs(speed), remaining, self.DISTANCE_SLOWDOWN_M,
                    self.MIN_LINEAR_SPEED,
                )
                motion.drive(linear_x=cmd_speed * direction)
                self._transport.wait_for_update(self._UPDATE_POLL_TIMEOUT_S)
        finally:
            motion.stop()

    def rotate_angle(
        self, degrees: float, speed: float = 45.0, timeout: float = 30.0
    ) -> bool:
        odom = self._wait_for_odom(min(timeout, self.ODOM_WAIT_TIMEOUT_S))
        if odom is None:
            return False
        direction = 1.0 if degrees >= 0 else -1.0
        target = abs(degrees)
        last_theta = odom["theta"]
        accumulated = 0.0
        remaining = target
        deadline = time.monotonic() + timeout
        motion = self._robot.motion
        try:
            while True:
                if time.monotonic() >= deadline or self._canceled():
                    return False
                odom = self._latest(protocol.EVENT_ODOM)
                if odom is not None:
                    theta = odom["theta"]
                    accumulated += self._normalize_angle(theta - last_theta)
                    last_theta = theta
                    # Signed, so a turn that went past the target ends here
                    # rather than being read as still short of it.
                    now_left = target - math.degrees(accumulated) * direction
                    step = max(remaining - now_left, 0.0)
                    remaining = now_left
                    if remaining <= max(self.ANGLE_TOLERANCE_DEG, step / 2):
                        return True
                cmd_deg = self._approach_speed(
                    abs(speed), remaining, self.ANGLE_SLOWDOWN_DEG,
                    self.MIN_ANGULAR_SPEED_DEG,
                )
                motion.drive(angular_z=math.radians(cmd_deg) * direction)
                self._transport.wait_for_update(self._UPDATE_POLL_TIMEOUT_S)
        finally:
            motion.stop()

    def drive_and_rotate(
        self,
        meters: float,
        degrees: float,
        speed: float = 0.3,
        turn_speed: float = 45.0,
        timeout: float = 30.0,
    ) -> bool:
        half = timeout / 2
        return self.drive_distance(meters, speed, half) and self.rotate_angle(
            degrees, turn_speed, half
        )

    def draw_square(
        self, side_m: float, speed: float = 0.3, turn_speed: float = 45.0
    ) -> bool:
        for _ in range(4):
            if not self.drive_distance(side_m, speed):
                return False
            if not self.rotate_angle(90.0, turn_speed):
                return False
        return True

    # --- command queue ---------------------------------------------------

    def enqueue(self, cmd_list: Iterable[Tuple[str, float]]) -> None:
        for item in cmd_list:
            self._queue.put(item)

    def run_queue(self, block: bool = True) -> bool:
        self._queue_cancel.clear()
        self._queue_done.clear()
        self._queue_ok = True
        self._queue_thread = threading.Thread(target=self._drain_queue, daemon=True)
        try:
            self._queue_thread.start()
        except RuntimeError:
            # No real OS threads available (Pyodide's default single-
            # threaded WASM build — see motion.py's MotionController for the
            # same constraint). Run the drain inline instead of backgrounding
            # it; `block=False` degrades to synchronous here since there's no
            # thread left to poll for later.
            self._queue_thread = None
            self._drain_queue()
            return self._queue_ok
        if block:
            self._queue_done.wait()
            return self._queue_ok
        return True

    def clear_queue(self) -> None:
        self._queue_cancel.set()
        with self._queue.mutex:
            self._queue.queue.clear()
        self._robot.motion.stop()

    def _drain_queue(self) -> None:
        try:
            while not self._queue_cancel.is_set():
                try:
                    kind, value = self._queue.get_nowait()
                except queue.Empty:
                    break
                if kind == "drive":
                    ok = self.drive_distance(value)
                elif kind == "rotate":
                    ok = self.rotate_angle(value)
                else:
                    ok = False
                self._queue_ok = self._queue_ok and ok
        finally:
            self._queue_done.set()

    # --- internal ----------------------------------------------------------

    def _canceled(self) -> bool:
        """Has ``clear_queue()`` cancelled the queue this call is part of?

        Without this the cancel flag is only read *between* queued items, so
        ``clear_queue()``'s ``motion.stop()`` is undone by this loop's very
        next ``motion.drive()`` — the robot pauses for one poll interval and
        then finishes the whole leg it was told to abandon.

        Gated on ``_queue_done`` so it only ever applies to a call the drain
        made: the flag stays set after ``clear_queue()`` returns, and a
        direct ``drive_distance()`` afterwards must not inherit it.
        """
        return not self._queue_done.is_set() and self._queue_cancel.is_set()

    def _wait_for_odom(self, timeout: float = ODOM_WAIT_TIMEOUT_S) -> Optional[dict]:
        deadline = time.monotonic() + timeout
        odom = self._latest(protocol.EVENT_ODOM)
        while odom is None:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            self._transport.wait_for_update(min(remaining, 1.0))
            odom = self._latest(protocol.EVENT_ODOM)
        return odom

    @staticmethod
    def _approach_speed(
        full: float, remaining: float, slowdown: float, floor: float
    ) -> float:
        """Speed for this step: ``full`` until the last ``slowdown`` of the
        leg, then in proportion to what is left, never under ``floor`` (or
        under ``full``, if the caller asked for something slower still)."""
        if remaining >= slowdown:
            return full
        return max(min(full, floor), full * max(remaining, 0.0) / slowdown)

    @staticmethod
    def _normalize_angle(angle: float) -> float:
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle
