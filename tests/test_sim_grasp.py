"""Picking things up in the simulator (`_sim_grasp.py`): the fingers stop on
the object, it is carried, and opening lets it go."""

from __future__ import annotations

import math

import pytest

from bonicos import BonicBot
from bonicos.transports import _sim_grasp as grasp

#: The A2's right arm, as the browser simulator hands it over (measured on
#: its 3-D model, 2026-12-19/21).
A2_HAND = {
    "shoulderJoint": "right_shoulder_pitch_joint",
    "elbowJoint": "right_elbow_joint",
    "gripperJoint": "right_gripper_finger1_joint",
    "shoulder": {"ahead": -0.014, "up": 0.566},
    "upperArm": {"ahead": 0, "up": -0.1247},
    "forearm": {"ahead": 0.031, "up": -0.1768},
    "right": 0.163,
    "reach": 0.035,
    "contactDeg": [[0.005, 4.7], [0.01, 12], [0.015, 19], [0.02, 27.8], [0.025, 36.3]],
}
#: Tables at the height that puts a level arm's grip half way up the bottle.
TABLE = {"id": "table", "x": 0.4, "y": -0.16, "sizeX": 0.5, "sizeY": 0.6, "height": 0.51}
DROP = {"id": "drop", "x": 0.4, "y": 1.84, "sizeX": 0.5, "sizeY": 0.6, "height": 0.51}
REACH = 90


def hand_at(shoulder_deg: float, x: float = 0.0) -> tuple:
    h = grasp.Hand(A2_HAND)
    return h.point(x, 0.0, 0.0, {"right_shoulder_pitch_joint": math.radians(shoulder_deg)})


@pytest.fixture
def bot():
    robot = BonicBot.simulated()
    yield robot
    robot.close()


def place_bottle(robot, *, creep: float = 0.15) -> dict:
    """A 5 cm bottle on the table, where the hand is with the arm level
    once the robot has crept ``creep`` metres ahead."""
    hx, hy, _ = hand_at(REACH, creep)
    bottle = {"id": "bottle", "x": hx, "y": hy, "z": 0.51, "radius": 0.025, "height": 0.17}
    robot._transport.set_grasp_world([bottle], [TABLE, DROP], A2_HAND)
    return bottle


def objects(robot) -> dict:
    return {o["id"]: o for o in robot._transport.get_state()["objects"]}


def gripper_deg(robot) -> float:
    return robot.arm.get_servo_angles()["rightGripper"]


def test_contact_angle_is_interpolated_by_radius() -> None:
    h = grasp.Hand(A2_HAND)
    assert h.contact_deg(0.025) == pytest.approx(36.3)
    assert h.contact_deg(0.0225) == pytest.approx(32.05)
    assert h.contact_deg(0.001) == pytest.approx(4.7)
    assert h.contact_deg(0.1) == pytest.approx(36.3)


def test_the_fingers_stop_on_the_bottle_and_close_grippers_returns(bot) -> None:
    place_bottle(bot)
    bot.move_right_arm(REACH, 0)
    assert bot.open_grippers() is True
    assert bot.drive_distance(0.15) is not False
    assert bot.close_grippers() is True
    # Stopped where the fingers touch a 5 cm bottle, not shut at -45°.
    assert gripper_deg(bot) == pytest.approx(36.3, abs=0.5)
    state = objects(bot)["bottle"]
    assert state["held"] and state["grabbed"] and state["on"] is None


def test_closing_again_while_holding_stays_on_the_bottle(bot) -> None:
    place_bottle(bot)
    bot.move_right_arm(REACH, 0)
    bot.open_grippers()
    bot.drive_distance(0.15)
    bot.close_grippers()
    bot.arm.set_grippers(-45, -45)
    assert gripper_deg(bot) == pytest.approx(36.3, abs=0.5)
    assert objects(bot)["bottle"]["held"]


def test_with_nothing_in_the_hand_the_gripper_shuts(bot) -> None:
    place_bottle(bot)
    bot.move_right_arm(REACH, 0)
    bot.open_grippers()
    assert bot.close_grippers() is True  # 0.15 m short of the bottle
    # Past where a bottle would have stopped it (the wait ends within 8.6° of -45°).
    assert gripper_deg(bot) < -35
    assert not objects(bot)["bottle"]["grabbed"]


def test_a_gripper_already_shut_grips_nothing(bot) -> None:
    place_bottle(bot)
    bot.move_right_arm(REACH, 0)
    bot.close_grippers()
    bot.drive_distance(0.15)
    bot.close_grippers()
    assert not objects(bot)["bottle"]["grabbed"]


def test_the_bottle_is_carried_and_set_down_on_the_drop_table(bot) -> None:
    place_bottle(bot)
    bot.move_right_arm(REACH, 0)
    bot.open_grippers()
    bot.drive_distance(0.15)
    bot.close_grippers()
    bot.drive_distance(-0.15)
    # Carried: it moved back with the hand.
    carried = objects(bot)["bottle"]
    assert carried["held"] and carried["x"] == pytest.approx(hand_at(REACH)[0], abs=0.02)
    # Over to the drop table, 2 m to the left, and let go there.
    bot._transport._y = 2.0
    bot._transport._x = 0.15
    bot._transport.get_state()
    bot.open_grippers()
    state = objects(bot)["bottle"]
    assert not state["held"] and state["on"] == "drop" and state["placedOn"] == ["drop"]
    assert state["z"] == pytest.approx(0.51)


def test_let_go_over_the_floor_it_falls(bot) -> None:
    place_bottle(bot)
    bot.move_right_arm(REACH, 0)
    bot.open_grippers()
    bot.drive_distance(0.15)
    bot.close_grippers()
    bot.drive_distance(-0.4)
    bot.open_grippers()
    state = objects(bot)["bottle"]
    assert state["fallen"] and state["z"] == 0 and state["on"] is None
    assert state["fellBecause"] == "floor"


def test_objects_are_sent_as_telemetry(bot) -> None:
    place_bottle(bot)
    event = bot._transport.read_telemetry().get(grasp.EVENT_SIM_OBJECTS)
    assert event["objects"][0]["id"] == "bottle"
    assert event["objects"][0]["on"] == "table"


def grab(robot) -> None:
    place_bottle(robot)
    robot.move_right_arm(REACH, 0)
    robot.open_grippers()
    robot.drive_distance(0.15)
    robot.close_grippers()


def test_the_bottle_turns_with_the_arm(bot) -> None:
    grab(bot)
    assert objects(bot)["bottle"]["tilt"] == pytest.approx(0, abs=0.01)
    bot.move_right_arm(REACH + 30, 0)
    state = objects(bot)["bottle"]
    assert math.degrees(state["tilt"]) == pytest.approx(30, abs=9)
    # Its foot swung ahead of the hand as the arm came up.
    hx, _, hz = grasp.Hand(A2_HAND).point(0.15, 0, 0, bot._transport.get_state()["joints"])
    assert state["x"] > hx + 0.03
    assert state["z"] > hz - state["holdDz"]


def test_let_go_tilted_it_falls_over_even_on_a_table(bot) -> None:
    grab(bot)
    bot.move_right_arm(REACH - 35, 0)
    bot.open_grippers()
    state = objects(bot)["bottle"]
    # Lying on the table it was over, its top pointing ahead (its foot swung back).
    assert state["fallen"] and state["fellBecause"] == "tilted"
    assert state["on"] == "table" and state["placedOn"] == []
    assert state["fallDir"] == pytest.approx(0, abs=0.05)


def test_dropped_from_too_high_it_tips_over(bot) -> None:
    grab(bot)
    # The arm's pitch kept at 90° (no tilt), the hand 6 cm higher.
    bot.move_right_arm(REACH + 30, -30)
    assert objects(bot)["bottle"]["tilt"] == pytest.approx(0, abs=0.02)
    bot.open_grippers()
    state = objects(bot)["bottle"]
    assert state["fallen"] and state["fellBecause"] == "dropped" and state["on"] == "table"


def test_a_shut_gripper_knocks_it_over(bot) -> None:
    place_bottle(bot)
    bot.move_right_arm(REACH, 0)
    bot.close_grippers()
    bot.drive_distance(0.15)
    state = objects(bot)["bottle"]
    assert state["fallen"] and state["fellBecause"] == "knocked"
    # Pushed the way the robot drove, and lying on the table.
    assert state["fallDir"] == pytest.approx(0, abs=0.2)
    assert state["on"] == "table" and not state["grabbed"]
    # Lying down, it can't be picked up.
    bot.open_grippers()
    bot.close_grippers()
    assert not objects(bot)["bottle"]["grabbed"]


def test_off_to_one_side_the_jaws_knock_it_over(bot) -> None:
    hx, hy, _ = hand_at(REACH, 0.15)
    bottle = {"id": "bottle", "x": hx, "y": hy + 0.04, "z": 0.51, "radius": 0.025, "height": 0.17}
    bot._transport.set_grasp_world([bottle], [TABLE], A2_HAND)
    bot.move_right_arm(REACH, 0)
    bot.open_grippers()
    bot.drive_distance(0.15)
    state = objects(bot)["bottle"]
    assert state["fellBecause"] == "knocked"
    # Pushed the way the robot drove, not off sideways.
    assert state["fallDir"] == pytest.approx(0, abs=0.35)


def test_a_turning_arm_sweeps_it_over_the_way_the_hand_swept(bot) -> None:
    # Where the hand will be 20° into a turn to the left: it comes at the bottle from the side.
    r = math.hypot(*hand_at(REACH)[:2])
    a = math.atan2(hand_at(REACH)[1], hand_at(REACH)[0]) + math.radians(20)
    bottle = {"id": "bottle", "x": r * math.cos(a), "y": r * math.sin(a), "z": 0.51,
              "radius": 0.025, "height": 0.17}
    bot._transport.set_grasp_world([bottle], [TABLE], A2_HAND)
    bot.move_right_arm(REACH, 0)
    bot.open_grippers()
    bot.rotate_angle(35)
    state = objects(bot)["bottle"]
    assert state["fellBecause"] == "knocked"
    # The hand was sweeping round the robot: across the radius, to the left.
    assert state["fallDir"] == pytest.approx(a + math.pi / 2, abs=0.4)


def test_driving_on_past_the_jaws_the_palm_pushes_it_over(bot) -> None:
    place_bottle(bot)
    bot.move_right_arm(REACH, 0)
    bot.open_grippers()
    bot.drive_distance(0.15 + 0.05)
    assert objects(bot)["bottle"]["fellBecause"] == "knocked"


def test_coming_in_centred_with_open_jaws_knocks_nothing(bot) -> None:
    place_bottle(bot)
    bot.move_right_arm(REACH, 0)
    bot.open_grippers()
    bot.drive_distance(0.15)
    state = objects(bot)["bottle"]
    assert not state["fallen"] and state["on"] == "table"


# --- Held to the claw's real shape (the A2's outline, measured on its 3-D model) ---

import json
import pathlib

A2_OUTLINE = json.loads((pathlib.Path(__file__).parent / "a2_hand_outline.json").read_text())
A2_CLAW_HAND = {**A2_HAND, "outline": {"levelDeg": 90, "fixed": A2_OUTLINE["fixed"],
                                       "moving": A2_OUTLINE["moving"]}}
#: The way in between the A2's open jaws: its fixed jaw's tip curls round in
#: front of the grip point, so a bottle comes in this far to the robot's left.
LANE_LEFT_M = 0.014


def place_on_claw_line(robot, *, left: float, creep: float = 0.15) -> None:
    hx, hy, _ = hand_at(REACH, creep)
    bottle = {"id": "bottle", "x": hx, "y": hy + left, "z": 0.51, "radius": 0.025, "height": 0.17}
    robot._transport.set_grasp_world([bottle], [TABLE, DROP], A2_CLAW_HAND)


def test_claw_outline_comes_in_by_the_way_between_the_jaws_and_grips(bot) -> None:
    bot.move_right_arm(REACH, 0)
    bot.open_grippers()
    place_on_claw_line(bot, left=LANE_LEFT_M)
    bot.drive_distance(0.15)
    assert not objects(bot)["bottle"]["fallen"]
    assert bot.close_grippers() is True
    state = objects(bot)["bottle"]
    assert state["held"] and state["grabbed"]
    # Pulled snug against the fixed jaw: the fingers stop where they touch it there.
    assert gripper_deg(bot) == pytest.approx(36.3, abs=0.5)
    hx, hy, _ = hand_at(REACH, 0.15)
    assert (state["x"], state["y"]) == (pytest.approx(hx, abs=0.003), pytest.approx(hy, abs=0.003))


def test_claw_outline_head_on_the_fixed_jaws_tip_knocks_it(bot) -> None:
    # Straight at the grip point, the tip of the fixed jaw runs into it first.
    bot.move_right_arm(REACH, 0)
    bot.open_grippers()
    place_on_claw_line(bot, left=0.0)
    bot.drive_distance(0.15)
    state = objects(bot)["bottle"]
    assert state["fallen"] and state["fellBecause"] == "knocked"
    assert state["fallDir"] == pytest.approx(0, abs=0.35)
    assert state["closest"] is None or state["closest"] > 0.03


def test_claw_outline_a_half_open_gripper_knocks_it(bot) -> None:
    bot.move_right_arm(REACH, 0)
    bot.set_grippers(20, 20)
    place_on_claw_line(bot, left=LANE_LEFT_M)
    bot.drive_distance(0.15)
    assert objects(bot)["bottle"]["fellBecause"] == "knocked"


def test_claw_outline_touches_only_when_the_claw_is_in_the_bottle() -> None:
    h = grasp.Hand(A2_CLAW_HAND)
    open_rad = math.radians(60)
    # At the grip point with the jaws open, nothing is in a 5 cm bottle...
    assert not h.claw_in(0.0, 0.0, 0.025, open_rad)
    assert not h.claw_in(0.0, -LANE_LEFT_M, 0.025, open_rad)
    # ...but shut, the finger is; and 5 cm ahead the fixed jaw's tip is.
    assert h.claw_in(0.0, 0.0, 0.025, math.radians(-45))
    assert h.claw_in(0.05, 0.0, 0.025, open_rad)


def _grip_in_the_lane(bot) -> None:
    bot.move_right_arm(REACH, 0)
    bot.open_grippers()
    place_on_claw_line(bot, left=LANE_LEFT_M)
    bot.drive_distance(0.15)
    bot.close_grippers()
    assert objects(bot)["bottle"]["held"]
    bot.open_grippers()
    state = objects(bot)["bottle"]
    assert not state["held"] and not state["fallen"] and state["on"] == "table"


def test_claw_outline_backing_straight_out_the_hook_drags_it_over(bot) -> None:
    # Pulled snug into the fixed jaw's hook, the hook's tip is in front of it.
    _grip_in_the_lane(bot)
    bot.drive_distance(-0.15)
    state = objects(bot)["bottle"]
    assert state["fallen"] and state["fellBecause"] == "knocked"
    # Dragged back towards the robot.
    assert abs(state["fallDir"]) == pytest.approx(math.pi, abs=0.4)


def test_claw_outline_a_small_turn_right_frees_the_claw_then_it_backs_out(bot) -> None:
    _grip_in_the_lane(bot)
    bot.rotate_angle(-3)
    bot.drive_distance(-0.15)
    assert not objects(bot)["bottle"]["fallen"]
