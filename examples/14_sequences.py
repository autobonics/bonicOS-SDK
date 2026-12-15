"""Sequences — play motions taught in the robot's Sequences tab (API.md §5a).

The robot plays a sequence itself, at real servo speed. `play_sequence()`
waits until it has finished unless you pass `wait=False`.
"""

from bonicos import BonicBot, CommandError

HOST = "192.168.29.54"  # robot/interface IP — e.g. 172.20.10.2 for the Gazebo sim


def main() -> None:
    with BonicBot(HOST) as robot:
        robot.wait_for_data()
        sequences = robot.list_sequences()
        print("Sequences on this robot:")
        for seq in sequences:
            print(f"  {seq['name']}: {seq['duration']} s at speed {seq['speed']}")
        if not sequences:
            print("  none — teach one in the robot's Sequences tab first")
            return

        name = sequences[0]["name"]
        input(f"This will move the robot's arms ({name}). Press Enter to continue (Ctrl+C aborts)")

        print("finished:", robot.play_sequence(name))           # waits
        print("faster:", robot.play_sequence(name, speed=1.5))  # 0.5 to 2.0 for this run

        robot.play_sequence(name, wait=False)                   # carries on while it plays
        robot.speak("Watch this!")
        print("finished:", robot.wait_for_sequence())

        try:
            robot.play_sequence("no such sequence")
        except CommandError as err:
            print("refused:", err.reason)                       # lists the ones it has


if __name__ == "__main__":
    main()
