"""Sequences in the simulator — the robot's player, as ``SimTransport`` uses it.

A real robot plays a sequence itself (bonicOS-robot-app
managers/sequence_player.py) from its saved copies. Here the host hands the
sequences over with :meth:`SimTransport.set_sequences` — in the browser, the
robot's own when one is picked, the public library's otherwise — and this
moves the simulated joints the same way: the same name matching, the same
`speed` rule (0.5–2, saved one unless given, lasts durationMs / speed), the
same move to the first pose, joints kept in their range and no faster than
the real servos (~88°/s), so a move too fast for the robot looks cut short
here too. Wheels hold each keyframe and are not scaled by speed.

Pure Python, no threads: it advances only when ``SimTransport`` ticks.
"""

from __future__ import annotations

import math
from typing import Dict, List, Optional, Tuple

from .. import protocol

#: The real servos' top speed (1000 units × 0.0878 deg/s).
MAX_DEG_S = 87.8
LEAD_IN_DEG_S = 45.0
LEAD_IN_MIN_S = 0.3
LEAD_IN_MAX_S = 3.0
AT_POSE_DEG = 2.0
#: The A2's track width; S/M differ a little, which only changes how fast a
#: sequence that turns the base turns.
DEFAULT_WHEEL_SEPARATION_M = 0.2895
BASE_KEYS = ("baseLeft", "baseRight")


def normalize_speed(value) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        return 1.0
    lo, hi = protocol.SEQUENCE_SPEED_RANGE
    return round(min(hi, max(lo, float(value))), 2)


def _frames(raw) -> List[dict]:
    out = []
    for frame in raw if isinstance(raw, list) else []:
        if isinstance(frame, dict):
            t, v = frame.get("t"), frame.get("v")
            if (isinstance(t, (int, float)) and isinstance(v, (int, float))
                    and not isinstance(t, bool) and not isinstance(v, bool)):
                out.append({"t": float(t), "v": float(v)})
    out.sort(key=lambda f: f["t"])
    return out


def normalize(raw: dict) -> Optional[dict]:
    """A sequence as the host gives it (the Firestore document's fields plus
    ``id``), or None if it has no id."""
    if not isinstance(raw, dict) or not raw.get("id"):
        return None
    tracks = {}
    for key, frames in (raw.get("tracks") or {}).items():
        kept = _frames(frames)
        if kept:
            tracks[str(key)] = kept
    duration = raw.get("durationMs")
    if not isinstance(duration, (int, float)) or isinstance(duration, bool) or duration <= 0:
        duration = max((f[-1]["t"] for f in tracks.values()), default=0.0)
    return {"id": str(raw["id"]), "name": str(raw.get("name") or ""),
            "durationMs": float(duration), "speed": normalize_speed(raw.get("speed")),
            "tracks": tracks}


def name_key(name: str) -> str:
    return " ".join(str(name).split()).casefold()


def sample(frames: List[dict], t_ms: float) -> float:
    if t_ms <= frames[0]["t"]:
        return frames[0]["v"]
    for a, b in zip(frames, frames[1:]):
        if t_ms <= b["t"]:
            if b["t"] == a["t"]:
                return b["v"]
            return a["v"] + (b["v"] - a["v"]) * (t_ms - a["t"]) / (b["t"] - a["t"])
    return frames[-1]["v"]


def sample_hold(frames: Optional[List[dict]], t_ms: float) -> float:
    if not frames or t_ms < frames[0]["t"]:
        return 0.0
    value = frames[0]["v"]
    for frame in frames:
        if frame["t"] > t_ms:
            break
        value = frame["v"]
    return value


def _ease(a: float, b: float, f: float) -> float:
    f = min(1.0, max(0.0, f))
    return a + (b - a) * (1 - math.cos(math.pi * f)) / 2


class SimSequencePlay:
    """One sequence playing: where each joint and wheel should be at a time."""

    def __init__(self, play_id: str, seq: dict, speed: float, joints: List[tuple],
                 base: Optional[dict], start: Dict[str, float], started_at: float,
                 wheel_separation: float) -> None:
        #: joints: (registry key, urdf name, frames, lo_deg, hi_deg)
        self.play_id = play_id
        self.seq = seq
        self.speed = speed
        self.joints = joints
        self.base = base
        self.started_at = started_at
        self.wheel_separation = wheel_separation
        self.first = {j[1]: self._clamp(j, sample(j[2], 0.0)) for j in joints}
        self.begin = {j[1]: start.get(j[1], self.first[j[1]]) for j in joints}
        gap = max((abs(self.first[u] - self.begin[u]) for u in self.first), default=0.0)
        self.lead_in = 0.0 if gap < AT_POSE_DEG else min(LEAD_IN_MAX_S, max(LEAD_IN_MIN_S, gap / LEAD_IN_DEG_S))
        self.length_s = seq["durationMs"] / 1000 / speed

    @staticmethod
    def _clamp(joint: tuple, deg: float) -> float:
        lo, hi = joint[3], joint[4]
        if lo is not None:
            deg = max(lo, deg)
        if hi is not None:
            deg = min(hi, deg)
        return deg

    def done(self, now: float) -> bool:
        return now - self.started_at >= self.lead_in + self.length_s

    def targets_deg(self, now: float) -> Dict[str, float]:
        t = now - self.started_at
        out = {}
        for joint in self.joints:
            urdf = joint[1]
            if t < self.lead_in:
                out[urdf] = _ease(self.begin[urdf], self.first[urdf], t / self.lead_in)
            else:
                at = min(self.seq["durationMs"], (t - self.lead_in) * self.speed * 1000)
                out[urdf] = self._clamp(joint, sample(joint[2], at))
        return out

    def twist(self, now: float) -> Tuple[float, float]:
        """(linear m/s, angular rad/s) the wheels ask for now."""
        t = now - self.started_at
        if not self.base or t < self.lead_in:
            return 0.0, 0.0
        at = (t - self.lead_in) * self.speed * 1000
        left = sample_hold(self.base.get("baseLeft"), at)
        right = sample_hold(self.base.get("baseRight"), at)
        return (left + right) / 2, (right - left) / self.wheel_separation


def plan(seq: dict, fitted_urdf, bounds_deg: Optional[Dict[str, Tuple[float, float]]]
         ) -> Tuple[List[tuple], Optional[dict], List[str]]:
    """The joints and wheels of ``seq`` this simulated robot moves, and the
    servos it skips. ``bounds_deg`` (registry key -> (lo, hi)) is the
    series' servos and their range; without it every fitted joint moves,
    unclamped."""
    joints, skipped, base = [], [], {}
    for key, frames in seq["tracks"].items():
        if key in BASE_KEYS:
            base[key] = frames
            continue
        try:
            name = protocol.SERVO_IDS[int(key)]
        except (ValueError, KeyError):
            skipped.append(str(key))
            continue
        urdf = protocol.JOINT_NAME_MAP[name]
        if urdf not in fitted_urdf or (bounds_deg is not None and name not in bounds_deg):
            skipped.append(name)
            continue
        lo, hi = (bounds_deg or {}).get(name, (None, None))
        joints.append((name, urdf, frames, lo, hi))
    return joints, (base or None), sorted(set(skipped))


def find(sequences: List[dict], name: str) -> Tuple[Optional[dict], Optional[str]]:
    for seq in sequences:
        if seq["id"] == name:
            return seq, None
    key = name_key(name)
    hits = [s for s in sequences if name_key(s["name"]) == key]
    if len(hits) > 1:
        return None, (f"there are {len(hits)} sequences called {name!r} — "
                      "rename one, or play it by id")
    return (hits[0] if hits else None), None


def step_toward(now_deg: float, target_deg: float, dt: float) -> float:
    """One joint's move toward its target in ``dt`` seconds, at most the
    servo's top speed."""
    reach = MAX_DEG_S * max(0.0, dt)
    if abs(target_deg - now_deg) <= reach:
        return target_deg
    return now_deg + math.copysign(reach, target_deg - now_deg)
