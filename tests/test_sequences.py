from __future__ import annotations

import math
import time

import pytest

import bonicos
from bonicos import protocol
from bonicos.exceptions import CommandError
from bonicos.transports.sim import SimTransport

# --- the controller, against the mock -------------------------------------


def test_list_sequences_gives_names_and_seconds_at_the_saved_speed(robot, transport) -> None:
    transport.script_ack(protocol.CMD_LIST_SEQUENCES, {"ok": True, "sequences": [
        {"id": "a", "name": "Talk", "durationMs": 10000, "speed": 2, "updatedAt": 1},
    ]})
    assert robot.sequences.list_sequences() == [
        {"name": "Talk", "id": "a", "speed": 2, "duration": 5.0}]


def test_play_sequence_sends_the_name_and_speed_and_waits_for_its_end(robot, transport) -> None:
    transport.script_ack(protocol.CMD_PLAY_SEQUENCE,
                         {"ok": True, "play_id": "p1", "duration_s": 1.0})
    transport.push_event(protocol.EVENT_SEQUENCE_STATUS,
                         {"play_id": "p1", "status": protocol.SEQUENCE_FINISHED})
    assert robot.sequences.play_sequence("talk", 1.5) is True
    sent = transport.sent[-1]
    assert (sent["type"], sent["name"], sent["speed"]) == ("play_sequence", "talk", 1.5)


def test_a_sequence_stopped_early_returns_false_and_one_that_failed_raises(robot, transport) -> None:
    transport.script_ack(protocol.CMD_PLAY_SEQUENCE,
                         {"ok": True, "play_id": "p2", "duration_s": 1.0})
    transport.push_event(protocol.EVENT_SEQUENCE_STATUS,
                         {"play_id": "p2", "status": protocol.SEQUENCE_STOPPED, "error": "x"})
    assert robot.sequences.play_sequence("talk") is False

    transport.script_ack(protocol.CMD_PLAY_SEQUENCE,
                         {"ok": True, "play_id": "p3", "duration_s": 1.0})
    transport.push_event(protocol.EVENT_SEQUENCE_STATUS,
                         {"play_id": "p3", "status": protocol.SEQUENCE_FAILED, "error": "servo lost"})
    with pytest.raises(CommandError, match="servo lost"):
        robot.sequences.play_sequence("talk")


def test_wait_false_returns_at_once_and_a_refusal_raises(robot, transport) -> None:
    transport.script_ack(protocol.CMD_PLAY_SEQUENCE,
                         {"ok": True, "play_id": "p4", "duration_s": 30.0})
    assert robot.sequences.play_sequence("talk", wait=False) is True
    assert robot.sequences.wait_for_sequence(timeout=0.05) is False

    transport.script_ack(protocol.CMD_PLAY_SEQUENCE,
                         {"ok": False, "error": "this robot has no sequence called 'wave'"})
    with pytest.raises(CommandError, match="no sequence called"):
        robot.sequences.play_sequence("wave")


# --- the simulator ----------------------------------------------------------

A_BOUNDS = {"rightGripper": (-45, 60), "rightElbow": (0, 45), "rightShoulderPitch": (-45, 180),
            "leftShoulderPitch": (-45, 180), "leftElbow": (0, 45), "leftGripper": (-45, 60),
            "neckYaw": (-90, 90)}


def _sim_robot(sequences, **kw):
    sim = SimTransport()
    sim.set_sequences(sequences, joint_bounds_deg=A_BOUNDS, **kw)
    bonicos.use_transport(sim)
    try:
        return bonicos.BonicBot(), sim
    finally:
        bonicos.use_transport(None)


def _talk(duration=400, speed=1, tracks=None, name="Talk"):
    return {"id": "talk-1", "name": name, "durationMs": duration, "speed": speed,
            "tracks": tracks or {"4": [{"t": 0, "v": 0}, {"t": duration, "v": 30}]}}


def test_the_simulator_plays_a_sequence_and_lists_what_it_has() -> None:
    robot, sim = _sim_robot([_talk()])
    assert [s["name"] for s in robot.list_sequences()] == ["Talk"]
    assert robot.play_sequence("TALK") is True
    elbow = sim.get_state()["joints"]["right_elbow_joint"]
    assert math.degrees(elbow) == pytest.approx(30, abs=1.0)


def test_the_simulator_keeps_servos_in_range_and_skips_ones_the_series_lacks() -> None:
    tracks = {"4": [{"t": 0, "v": 0}, {"t": 300, "v": 40}, {"t": 600, "v": 80}],
              "3": [{"t": 0, "v": 50}]}   # rightWristYaw: not an A-series servo
    robot, sim = _sim_robot([_talk(duration=600, tracks=tracks)])
    result = sim.send({"type": "play_sequence", "name": "talk"})
    ack = sim.wait_for_ack(result, 1.0)
    assert ack["skipped"] == ["rightWristYaw"]
    deadline = time.monotonic() + 5
    while (sim.read_telemetry().get("sequence_status") or {}).get("play_id") != ack["play_id"]:
        assert time.monotonic() < deadline
        sim.wait_for_update()
        time.sleep(0.01)
    for _ in range(20):
        sim.wait_for_update()
        time.sleep(0.02)
    assert math.degrees(sim.get_state()["joints"]["right_elbow_joint"]) == pytest.approx(45, abs=0.5)


def test_the_simulator_moves_no_faster_than_the_real_servos() -> None:
    # 0 -> 120 deg in 0.2 s asks for 600 deg/s; the servo does ~88.
    tracks = {"7": [{"t": 0, "v": 0}, {"t": 200, "v": 120}]}
    robot, sim = _sim_robot([_talk(duration=200, tracks=tracks)])
    robot.play_sequence("talk")
    shoulder = math.degrees(sim.get_state()["joints"]["right_shoulder_pitch_joint"])
    assert shoulder < 60


def test_speed_and_a_missing_name_in_the_simulator() -> None:
    robot, sim = _sim_robot([_talk(duration=1000, speed=2)],
                            missing_hint="Pick a robot to use its own sequences.")
    ack = sim.wait_for_ack(sim.send({"type": "play_sequence", "name": "talk"}), 1.0)
    assert ack["speed"] == 2 and ack["duration_s"] == 0.5
    ack = sim.wait_for_ack(sim.send({"type": "play_sequence", "name": "talk", "speed": 0.5}), 1.0)
    assert ack["duration_s"] == 2.0
    robot.stop_sequence()
    with pytest.raises(CommandError, match=r"no sequence called 'wave'.*'Talk'.*Pick a robot"):
        robot.play_sequence("wave")
    with pytest.raises(CommandError, match="speed must be"):
        robot.play_sequence("talk", speed=3)


def test_in_the_simulator_a_servo_command_or_drive_stops_a_sequence() -> None:
    tracks = {"4": [{"t": 0, "v": 0}, {"t": 5000, "v": 40}],
              "baseLeft": [{"t": 0, "v": 0.1}, {"t": 5000, "v": 0}],
              "baseRight": [{"t": 0, "v": 0.1}, {"t": 5000, "v": 0}]}
    robot, sim = _sim_robot([_talk(duration=5000, tracks=tracks)])
    robot.play_sequence("talk", wait=False)
    robot.set_servos({"rightElbow": 10}, wait=False)
    assert robot.wait_for_sequence(timeout=1) is False
    assert sim.read_telemetry()["sequence_status"]["error"] == "a servo command moved rightElbow"

    robot.play_sequence("talk", wait=False)
    robot.drive(0.1, 0)
    assert robot.wait_for_sequence(timeout=1) is False
    assert "driven" in sim.read_telemetry()["sequence_status"]["error"]


def test_a_sequence_that_drives_moves_the_simulated_base() -> None:
    tracks = {"baseLeft": [{"t": 0, "v": 0.2}, {"t": 500, "v": 0}],
              "baseRight": [{"t": 0, "v": 0.2}, {"t": 500, "v": 0}]}
    robot, sim = _sim_robot([_talk(duration=500, tracks=tracks)])
    assert robot.play_sequence("talk") is True
    x = sim.get_state()["pose"]["x"]
    assert 0.05 < x < 0.15
    sim.wait_for_update()
    assert sim.get_state()["pose"]["x"] == pytest.approx(x, abs=0.01)
