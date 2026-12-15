"""Lidar distance — how far is it that way? (API.md §8).

`get_distance(angle)` is metres from the robot's centre to the nearest thing
the lidar sees: 0 ahead, 90 left, -90 right, 180 behind. `math.inf` means
nothing in range that way. It raises `SensorUnavailable` when the robot sends
no scans, or its own body hides that direction (an A2 cannot see behind
itself).

The first half only reads; the second drives forward until something is
0.4 m ahead, then turns towards the more open side.
"""

import math

from bonicos import BonicBot, SensorUnavailable

HOST = "192.168.29.54"  # robot/interface IP — e.g. 172.20.10.2 for the Gazebo sim


def show(robot: BonicBot, angle: float) -> None:
    try:
        d = robot.get_distance(angle)
        print(f"  {angle:5.0f} deg: {'nothing in range' if math.isinf(d) else f'{d:.2f} m'}")
    except SensorUnavailable as err:
        print(f"  {angle:5.0f} deg: {err}")


def main() -> None:
    with BonicBot(HOST) as robot:
        robot.wait_for_data()
        print("Distances around the robot:")
        for angle in (0, 45, 90, 135, 180, -135, -90, -45):
            show(robot, angle)

        # `width` is how wide a slice to look at: wider catches thin things
        # such as chair legs, narrower points more exactly.
        print("ahead, 30 degrees wide:", robot.get_distance(0, width=30))

        input(
            "Next the robot drives forward until something is 0.4 m ahead. "
            "Press Enter to continue (Ctrl+C aborts)"
        )
        while robot.get_distance() > 0.4:
            robot.drive(linear_x=0.15)
            robot.wait_for_update()
        robot.stop()
        left, right = robot.get_distance(90), robot.get_distance(-90)
        robot.rotate_angle(90 if left > right else -90)


if __name__ == "__main__":
    main()
