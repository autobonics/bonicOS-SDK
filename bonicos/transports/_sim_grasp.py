"""Picking things up in the simulator — objects the gripper closes on.

The host hands ``SimTransport`` the objects that can be picked up (upright
cylinders: a small bottle), the table tops they stand on, and where the
robot's hand is (its arm's lengths and joints, measured on the robot's 3-D
model) with :meth:`SimTransport.set_grasp_world`. From then on, every tick:

- **The fingers stop on the object.** When the hand is round an object and
  the gripper closes past the angle at which its fingers touch an object
  that wide, the gripper stops there, as a real servo stalls against what it
  holds. Its move ends; ``get_servo_angles()`` reads the stalled angle, and
  the object is held. A gripper that was already shut when the hand got
  there holds nothing.
- **A held object moves with the hand, and turns with it.** It is gripped
  upright; raising or lowering the arm after that tilts it by as much (the
  arm's pitch, shoulder plus elbow), about the robot's sideways axis.
  Commands to close further stall at the same angle.
- **Opening lets it go:** past the touching angle (by ``RELEASE_DEG``) the
  object stands on the table under it, or falls to the floor and lies there.
  Let go tilted more than ``STAND_MAX_TILT_DEG``, or dropped from more than
  ``DROP_MAX_M`` over the table, it falls over on the table.
- **The hand knocks it over** when it runs into a standing object without
  taking it between open jaws: the gripper shut (or not open wider than
  the object), the object off to one side of the jaws, or pushed on by the
  palm. It falls the way the hand was moving. A hand given its claw's
  outline (``Hand``'s ``outline``) is held to the claw's real shape while
  the arm is about level: any part of the claw or wrist, or the moving
  finger where it is now, more than ``KNOCK_DEPTH_M`` into the object
  knocks it, so the way in is only where the open jaws leave room. Its
  fingers close on an object within ``GRAB_M`` of the middle of the jaws,
  pulling it snug against the fixed jaw.

Whatever falls over lies on its side, on the table under its foot or on the
floor, and can't be picked up again: ``fallen`` with ``fellBecause``
(``"floor"``, ``"tilted"``, ``"dropped"``, ``"knocked"``) and ``fallDir``,
the way its top points (radians, world frame).

What happened is sent as ``sim_objects`` telemetry and returned by
``get_state()``, so a host draws and marks what the simulator did rather
than working it out again.

No physics engine: a fixed set of rules, the same every run. Pure Python,
no threads: it advances only when ``SimTransport`` ticks.
"""

from __future__ import annotations

import math
from typing import Dict, List, Optional, Sequence, Tuple

#: The telemetry event the objects' state is sent as. Simulator-only: no
#: robot sends it.
EVENT_SIM_OBJECTS = "sim_objects"

#: How far past the touching angle the gripper opens before the object
#: drops out of it.
RELEASE_DEG = 4.0
#: An object counts as round the hand from a third of the way up it to this
#: far over its top.
ABOVE_TOP_M = 0.03
#: Let go tilted more than this, it falls over wherever it is.
STAND_MAX_TILT_DEG = 20.0
#: Let go with its foot higher than this over the table, it tips over.
DROP_MAX_M = 0.05
#: The fingers' reach beyond the middle of the jaws: the hand touches an
#: object whose axis is within its radius plus this.
FINGER_M = 0.02
#: How far behind the middle of the jaws an object can go before the palm
#: pushes it.
PALM_M = 0.02
#: A hand that moved less than this in a tick counts as still: the way it
#: pushes is the way it last moved (the simulator moves it without noise, so
#: one tick's step says it; a trail over the last centimetres pointed the old
#: way for a while after the hand reversed).
STILL_M = 1e-6
#: With a claw outline: how far a part of the claw may go into an object
#: before it knocks it (the outline is on a 2 mm grid).
KNOCK_DEPTH_M = 0.003
#: With a claw outline: an object whose axis is this close to the middle of
#: the jaws, clear of the claw, is gripped when the fingers close on it.
GRAB_M = 0.02
#: With a claw outline: the arm counts as level (the outline's pose) within
#: this of ``levelDeg``; otherwise the simpler rule is used.
LEVEL_TOL_DEG = 20.0


class Hand:
    """Where the middle of the gripper's fingers is, and how wide they are.

    Wire form (camelCase, metres, degrees)::

        {"shoulderJoint", "elbowJoint", "gripperJoint",  # URDF names
         "shoulder": {"ahead", "up"},   # the shoulder pivot, robot frame
         "upperArm": {"ahead", "up"},   # shoulder to elbow, arm hanging
         "forearm": {"ahead", "up"},    # elbow to the fingers, arm hanging
         "right": 0.159,                # the hand's distance right of centre
         "reach": 0.035,                # how far off the object's axis grips
         "contactDeg": [[radius, deg], ...],  # where the fingers touch
         "outline": {                   # optional: the claw's real shape
             "levelDeg": 90,            # the arm pitch it was measured at
             "fixed": [[ahead, right], ...],         # claw and wrist
             "moving": [[deg, [[ahead, right], ...]], ...]}}  # the finger

    The shoulder pitches about a sideways axis: 0 rad hangs the arm down,
    +90° points it ahead; the elbow adds to it. ``contactDeg`` gives, for an
    object's radius, the gripper angle at which the fingers meet it, closing
    from open (larger angles are more open); between entries it is
    interpolated, beyond them the nearest is used. ``outline`` gives the
    edge of the hand's cross-section at an object's height, in metres from
    the middle of the jaws (ahead along the robot's heading, and to its
    right), with the arm at ``levelDeg``; the moving finger's at each
    gripper angle (the nearest is used).
    """

    def __init__(self, wire: dict) -> None:
        self.shoulder_joint = str(wire["shoulderJoint"])
        self.elbow_joint = str(wire["elbowJoint"])
        self.gripper_joint = str(wire["gripperJoint"])
        self.shoulder = _ahead_up(wire["shoulder"])
        self.upper_arm = _ahead_up(wire["upperArm"])
        self.forearm = _ahead_up(wire["forearm"])
        self.right = float(wire.get("right", 0.0))
        self.reach = float(wire.get("reach", 0.035))
        table = sorted((float(r), float(d)) for r, d in wire.get("contactDeg") or [])
        if not table:
            raise ValueError("hand: contactDeg needs at least one [radius, deg]")
        self.contact_table: List[Tuple[float, float]] = table
        outline = wire.get("outline") or None
        self.level_rad: Optional[float] = None
        self.claw_fixed: List[Tuple[float, float]] = []
        self.claw_moving: List[Tuple[float, List[Tuple[float, float]]]] = []
        if outline:
            self.level_rad = math.radians(float(outline.get("levelDeg", 90.0)))
            self.claw_fixed = [(float(a), float(r)) for a, r in outline.get("fixed") or []]
            self.claw_moving = sorted(
                (math.radians(float(deg)), [(float(a), float(r)) for a, r in pts])
                for deg, pts in outline.get("moving") or [])

    def claw_level(self, joints: Dict[str, float]) -> bool:
        """Has the hand a claw outline, and is the arm about level, as it
        was measured?"""
        return (self.level_rad is not None
                and abs(self.pitch(joints) - self.level_rad) <= math.radians(LEVEL_TOL_DEG))

    def claw_in(self, ahead: float, right: float, radius: float, grip: float,
                fixed: bool = True, moving: bool = True) -> bool:
        """Is part of the claw (the gripper at ``grip`` radians) more than
        ``KNOCK_DEPTH_M`` inside a circle this wide at (ahead, right) from
        the middle of the jaws?"""
        limit = (radius - KNOCK_DEPTH_M) ** 2
        pts: List[Tuple[float, float]] = []
        if fixed:
            pts = self.claw_fixed
        if moving and self.claw_moving:
            finger = min(self.claw_moving, key=lambda m: abs(m[0] - grip))[1]
            pts = pts + finger if pts else finger
        for a, r in pts:
            if (a - ahead) ** 2 + (r - right) ** 2 < limit:
                return True
        return False

    def point(self, x: float, y: float, theta: float, joints: Dict[str, float]) -> Tuple[float, float, float]:
        """The middle of the fingers in the world, for a pose and joint
        angles in radians (a missing joint counts as 0)."""
        s = joints.get(self.shoulder_joint, 0.0)
        e = joints.get(self.elbow_joint, 0.0)
        ua, uu = _pitch(self.upper_arm, s)
        fa, fu = _pitch(self.forearm, s + e)
        ahead = self.shoulder[0] + ua + fa
        up = self.shoulder[1] + uu + fu
        c, n = math.cos(theta), math.sin(theta)
        return (x + ahead * c + self.right * n, y + ahead * n - self.right * c, up)

    def pitch(self, joints: Dict[str, float]) -> float:
        """How far the forearm is pitched up from hanging down, radians."""
        return joints.get(self.shoulder_joint, 0.0) + joints.get(self.elbow_joint, 0.0)

    def contact_deg(self, radius: float) -> float:
        """The gripper angle at which the fingers touch an object this wide."""
        t = self.contact_table
        if radius <= t[0][0]:
            return t[0][1]
        for (r0, d0), (r1, d1) in zip(t, t[1:]):
            if radius <= r1:
                return d0 + (d1 - d0) * (radius - r0) / (r1 - r0) if r1 > r0 else d1
        return t[-1][1]


def _ahead_up(v: dict) -> Tuple[float, float]:
    return (float(v.get("ahead", 0.0)), float(v.get("up", 0.0)))


def _pitch(v: Tuple[float, float], a: float) -> Tuple[float, float]:
    """``(ahead, up)`` turned by ``a`` radians, from hanging down towards
    pointing ahead."""
    return (v[0] * math.cos(a) - v[1] * math.sin(a), v[0] * math.sin(a) + v[1] * math.cos(a))


class Surface:
    """A table top: ``{"id", "x", "y", "sizeX", "sizeY", "height"}``."""

    def __init__(self, wire: dict) -> None:
        self.id = str(wire["id"])
        self.x = float(wire["x"])
        self.y = float(wire["y"])
        self.size_x = float(wire["sizeX"])
        self.size_y = float(wire["sizeY"])
        self.height = float(wire["height"])

    def under(self, x: float, y: float, inset: float) -> bool:
        return (abs(x - self.x) <= self.size_x / 2 - inset
                and abs(y - self.y) <= self.size_y / 2 - inset)


class GraspObject:
    """An upright cylinder: ``{"id", "x", "y", "z", "radius", "height"}``,
    standing with its base's centre at (x, y, z)."""

    def __init__(self, wire: dict, surfaces: Sequence[Surface], hand: Hand) -> None:
        self.id = str(wire["id"])
        self.x = float(wire["x"])
        self.y = float(wire["y"])
        self.z = float(wire.get("z", 0.0))
        self.radius = float(wire["radius"])
        self.height = float(wire["height"])
        self.contact_rad = math.radians(hand.contact_deg(self.radius))
        under = _surface_under(surfaces, self.x, self.y, self.radius)
        self.on: Optional[str] = under.id if (under and self.z > 0) else None
        self.held = False
        self.fallen = False
        self.grabbed = False
        self.hold_dz = 0.0
        #: The arm's pitch when it was gripped, and how far it has turned
        #: since (radians, + when the arm has been raised: its foot swings
        #: ahead). Its heading is the robot's while held.
        self.grab_pitch = 0.0
        self.tilt = 0.0
        self.heading = 0.0
        self.placed_on: List[str] = []
        #: Why it fell over, and the way its top points (world radians).
        self.fell_because: Optional[str] = None
        self.fall_dir = 0.0
        #: For feedback: the hand's closest approach to its axis (metres,
        #: across) while it stood free, counting only when the hand was at
        #: its height; and whether the gripper was ever open round it.
        self.closest = math.inf
        self.was_open_round = False

    def snapshot(self) -> dict:
        closest = None if math.isinf(self.closest) else round(self.closest, 4)
        return {
            "id": self.id,
            "x": round(self.x, 4),
            "y": round(self.y, 4),
            "z": round(self.z, 4),
            "on": self.on,
            "held": self.held,
            "fallen": self.fallen,
            "grabbed": self.grabbed,
            "holdDz": round(self.hold_dz, 4),
            "tilt": round(self.tilt, 4),
            "heading": round(self.heading, 4),
            "placedOn": list(self.placed_on),
            "fellBecause": self.fell_because,
            "fallDir": round(self.fall_dir, 4),
            "closest": closest,
            "wasOpenRound": self.was_open_round,
            "contactDeg": round(math.degrees(self.contact_rad), 2),
        }


def _in_hand(o: GraspObject, hx: float, hy: float, heading: float) -> Tuple[float, float]:
    """Where an object's axis is from the middle of the jaws: ahead along
    the robot's heading, and to its right."""
    dx, dy = o.x - hx, o.y - hy
    c, n = math.cos(heading), math.sin(heading)
    return (dx * c + dy * n, dx * n - dy * c)


def _surface_under(surfaces: Sequence[Surface], x: float, y: float, radius: float) -> Optional[Surface]:
    for s in surfaces:
        if s.under(x, y, radius / 2):
            return s
    return None


class GraspWorld:
    """The objects, the tables and the hand, stepped once a tick."""

    def __init__(self, objects: Sequence[dict], surfaces: Sequence[dict], hand: dict) -> None:
        self.hand = Hand(hand)
        self.surfaces = [Surface(s) for s in surfaces or []]
        self.objects = [GraspObject(o, self.surfaces, self.hand) for o in objects or []]
        #: Where the hand was last tick, and the way it last moved (world
        #: radians; None until it has), for which way it pushes.
        self._last_hand: Optional[Tuple[float, float]] = None
        self._way: Optional[float] = None

    def snapshot(self) -> List[dict]:
        return [o.snapshot() for o in self.objects]

    def step(
        self,
        pose: Tuple[float, float, float],
        joints: Dict[str, float],
        ramps: dict,
        grip_before: Optional[float],
    ) -> bool:
        """Advance one tick, after the servos have moved. ``joints`` and
        ``ramps`` are ``SimTransport``'s own: a stalled gripper is written
        back into them. ``grip_before`` is the gripper's angle (radians)
        before this tick moved it. Returns whether anything changed."""
        gj = self.hand.gripper_joint
        if gj not in joints:
            return False
        grip = joints[gj]
        before = grip if grip_before is None else grip_before
        hx, hy, hz = self.hand.point(pose[0], pose[1], pose[2], joints)
        if self._last_hand is not None:
            mx, my = hx - self._last_hand[0], hy - self._last_hand[1]
            if math.hypot(mx, my) > STILL_M:
                self._way = math.atan2(my, mx)
        self._last_hand = (hx, hy)
        changed = False

        held = next((o for o in self.objects if o.held), None)
        if held is not None:
            self._carry(held, pose, joints, hx, hy, hz)
            # Opening past the touching angle lets go (a finger still closing
            # on what it was pulled in by is not opening).
            if grip > held.contact_rad + math.radians(RELEASE_DEG) and grip > before:
                self._let_go(held)
                return True
            if grip < held.contact_rad:
                self._stall(joints, ramps, held.contact_rad)
            return True

        for o in self.objects:
            if o.fallen:
                continue
            in_band = o.z + o.height / 3 <= hz <= o.z + o.height + ABOVE_TOP_M
            if not in_band:
                continue
            d = math.hypot(hx - o.x, hy - o.y)
            if d < o.closest - 0.005:
                o.closest = d
                changed = True
            claw = self.hand.claw_level(joints)
            if d > (GRAB_M if claw else self.hand.reach):
                continue
            if claw:
                ahead, right = _in_hand(o, hx, hy, pose[2])
                if self.hand.claw_in(ahead, right, o.radius, grip, moving=False):
                    continue  # the knock rule below has it
            if grip > o.contact_rad and not o.was_open_round:
                o.was_open_round = True
                changed = True
            # Closing across the touching angle this tick, round it (or, held
            # to the claw's shape, the closing finger reaching it): the
            # fingers stop on it; it is pulled snug against the fixed jaw.
            closing_on = (before > o.contact_rad >= grip
                          or (claw and o.was_open_round and grip < before
                              and self.hand.claw_in(ahead, right, o.radius, grip, fixed=False)))
            if closing_on:
                if grip <= o.contact_rad:
                    self._stall(joints, ramps, o.contact_rad)
                o.held = True
                o.grabbed = True
                o.on = None
                o.hold_dz = hz - o.z
                o.grab_pitch = self.hand.pitch(joints)
                o.tilt = 0.0
                o.heading = pose[2]
                return True
        for o in self.objects:
            if not o.fallen and self._knocks(o, pose[2], grip, hx, hy, hz, joints):
                way = self._way if self._way is not None else math.atan2(o.y - hy, o.x - hx)
                self._fall(o, "knocked", way)
                changed = True
        return changed

    def _knocks(self, o: GraspObject, heading: float, grip: float,
                hx: float, hy: float, hz: float, joints: Dict[str, float]) -> bool:
        """Is the hand running into this standing object, rather than
        taking it between open jaws?"""
        if not (o.z + FINGER_M <= hz <= o.z + o.height):
            return False
        if self.hand.claw_level(joints):
            if math.hypot(o.x - hx, o.y - hy) > 0.12 + o.radius:
                return False
            ahead, right = _in_hand(o, hx, hy, heading)
            return self.hand.claw_in(ahead, right, o.radius, grip)
        dx, dy = o.x - hx, o.y - hy
        if math.hypot(dx, dy) >= o.radius + FINGER_M:
            return False
        # Where it is from the middle of the jaws: ahead along the robot's
        # heading, and to the side.
        ahead = dx * math.cos(heading) + dy * math.sin(heading)
        side = -dx * math.sin(heading) + dy * math.cos(heading)
        between_jaws = (grip > o.contact_rad and abs(side) <= self.hand.reach
                        and ahead >= -PALM_M)
        return not between_jaws

    def _fall(self, o: GraspObject, because: str, way: float) -> None:
        """Over it goes, its top pointing ``way``: lying on the table under
        its foot, or on the floor."""
        table = _surface_under(self.surfaces, o.x, o.y, o.radius)
        # Any of it still over the top (a foot pushed down into the table
        # while held counts too): it lands on the table.
        lands_on_table = table is not None and o.z + o.height > table.height
        o.held = False
        o.fallen = True
        o.fell_because = because
        o.fall_dir = way
        o.tilt = 0.0
        o.z = table.height if lands_on_table else 0.0
        o.on = table.id if lands_on_table else None

    def _stall(self, joints: Dict[str, float], ramps: dict, angle: float) -> None:
        gj = self.hand.gripper_joint
        joints[gj] = angle
        ramp = ramps.get(gj)
        # Only a move that closes further ends here; one that opens goes on.
        if ramp is not None and ramp[1] < angle:
            del ramps[gj]

    def _carry(self, o: GraspObject, pose: Tuple[float, float, float], joints: Dict[str, float],
               hx: float, hy: float, hz: float) -> None:
        """Put a held object's foot where the hand holds it, turned with the
        arm since it was gripped."""
        o.tilt = self.hand.pitch(joints) - o.grab_pitch
        o.heading = pose[2]
        # The foot hangs `hold_dz` below the hand while upright; the arm
        # turning by `tilt` swings it ahead as it turns the hand.
        ahead, up = _pitch((0.0, -o.hold_dz), o.tilt)
        o.x = hx + ahead * math.cos(pose[2])
        o.y = hy + ahead * math.sin(pose[2])
        o.z = hz + up

    def _let_go(self, o: GraspObject) -> None:
        o.held = False
        if abs(o.tilt) > math.radians(STAND_MAX_TILT_DEG):
            # Its top falls the way it leans: back when its foot swung ahead.
            self._fall(o, "tilted", o.heading + (math.pi if o.tilt > 0 else 0.0))
            return
        o.tilt = 0.0
        table = _surface_under(self.surfaces, o.x, o.y, o.radius)
        if table is None:
            self._fall(o, "floor", o.heading)
        elif o.z > table.height + DROP_MAX_M:
            self._fall(o, "dropped", o.heading)
        else:
            o.z = table.height
            o.on = table.id
            o.placed_on.append(table.id)
