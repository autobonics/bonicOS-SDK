# bonicos

**The Python SDK for BonicBot robots.** Drive the base, move the arms, run
navigation and mapping, and read live sensor telemetry — from your own laptop
or from a program running on the robot itself, with the same code either way.

```bash
pip install bonicos
```

```python
from bonicos import BonicBot

with BonicBot("192.168.1.50") as robot:
    robot.move_forward(speed=0.3, duration=2)
    robot.move_left_arm(shoulder=45, elbow=30)
    print(robot.get_battery(), "%")
# motors stopped and the connection closed, even on an exception
```

Requires Python 3.10+. Pure Python — the same wheel runs on a laptop, a
Raspberry Pi, or a Jetson.

---

## Connecting

`bonicos` talks to the robot over your local network. You need the robot's
address:

```python
robot = BonicBot("192.168.1.50")
```

If the environment already knows which robot you mean, a bare `BonicBot()`
works. That's the case when your program runs **on the robot**, where
`BONICOS_HOST` is set for you — so a script you developed on your laptop
needs no edits to run on the robot. You can also set that variable yourself,
or install `bonicos[discovery]` to find a robot by mDNS.

On a classroom LAN with several robots, `robot_id` is optional but useful:
pin it and the connection only succeeds against that specific robot —

```python
robot = BonicBot("192.168.1.50", robot_id="M1_001")
```

— and it doubles as the filter for `bonicos[discovery]` when you don't
know the address either (`BonicBot(robot_id="M1_001")`). Leave it off for
the common case of one robot, or a `host` you already trust.

> **Anyone on the same network can connect.** There is no authentication yet
> — `robot_id` is a wrong-robot guard, not a password. Run robots on a
> network you trust.

No robot handy? `BonicBot.simulated()` connects to a fake one instead —
driving, arms, and telemetry all behave for real, with no network and no
hardware required.

---

## What you can do

| Area | Examples |
|---|---|
| **Motion** | `move_forward`, `move_backward`, `turn_left`, `turn_right`, `stop`, raw `drive` |
| **Precise motion** | `drive_distance`, `rotate_angle`, `drive_and_rotate`, `draw_square`, queued routines |
| **Navigation** | `go_to(x, y)`, `navigate_waypoints`, `cancel_goal`, `wait_for_goal`, `get_plan` |
| **Mapping** | `enter_mapping_mode`, `start_mapping`, `save_map`, `list_maps`, `enter_navigation_mode` |
| **Arms & grippers** | `move_left_arm`, `move_right_arm`, `set_servos`, `set_gripper`, `set_neck`, `get_servo_angles` |
| **Sequences** | `play_sequence("Wave")`, `wait_for_sequence`, `stop_sequence`, `list_sequences` — motions taught in the robot's Sequences tab |
| **Sensors** | `get_position`, `get_battery`, `get_imu`, `get_distance(angle)` (lidar), `get_scan`, `wait_for_update` |
| **Camera** | `get_camera_frame()` → BGR numpy arrays (needs `pip install bonicos[camera]`) |
| **System** | `speak`, `run_agent` / `stop_agent`, `health`, session status and recovery |

Full reference with every signature: **[API.md](./API.md)**.

Movement calls block until the robot actually gets there — `move_left_arm(...)`
returns when the joint has converged on its target, not when the command was
merely acknowledged.

### Not yet working on the robot

Some commands are accepted and silently do nothing on current robot firmware.
Your code runs; that actuator just doesn't move. They are marked **🔌 stub** in
[API.md](./API.md):

- Nav2 lifecycle — `start_navigation`, `stop_navigation`
- `servo_single`

Head expression (`set_expression`, `look`) is **live on A and S series**, and
every `HeadMode` expression is a real face on both. The LED-matrix `display_*`
calls are A series only — the S display shows preset expressions and refuses
them. All of it needs the base stack up, and a robot with no face display
answers with an error rather than pretending.

Everything else in the table above is live. Autonomous exploration is not in
this release; object, face and pose detection are in `bonicos.ai` (API.md §9.1).

> **On Lite robots** (`s1-lite`, `a2-lite`) navigation and mapping are not
> stubs — they are absent, and raise `CommandError` rather than silently doing
> nothing. Motion, arms, display, speech, sensors and camera all work.
> The SDK does not check capability at runtime and the robot does not advertise
> it: **[API.md](./API.md)** is the reference for what each model supports —
> every section carries an **On Lite** line.

---

## Safety

- Use the context-manager form (`with BonicBot(...) as robot:`) or call
  `robot.close()` in a `finally`. Both stop the robot on the way out.
- The robot stops its own motors if it stops hearing from you (roughly 400 ms),
  so a crashed script or a dropped connection will not leave it driving. That
  backstop covers driving only — a navigation goal keeps running, so cancel it
  explicitly if you're bailing out.

---

## Installing extras

```bash
pip install bonicos              # driving, arms, navigation, telemetry
pip install bonicos[camera]      # + camera frames (aiortc, numpy)
pip install bonicos[discovery]   # + find a robot by mDNS
```

Each extra reports what's missing if you use a feature without it, rather than
failing with an import error.

---

## Documentation

- **[API.md](./API.md)** — every class and method, with blocking behaviour and
  worked examples. Also the capability reference: each section's **On Lite**
  line says what that model supports.
- **[PROTOCOL.md](./PROTOCOL.md)** — the wire protocol, if you're writing your
  own client or working on the robot side.
- **[examples/](./examples/)** — eleven runnable scripts, laptop or robot.
- **[CHANGELOG.md](./CHANGELOG.md)** — what changed between releases, including
  breaking changes and how to migrate.

## Releasing a new version

For maintainers. Every release needs a git tag, pushed to GitHub: the tag is
the only record of which commit a version was built from.

1. Set `__version__` in `bonicos/__init__.py` and add the version to
   `CHANGELOG.md`.
2. Commit both and get the commit onto `main`.
3. Tag that commit on `main` and push the tag, before building the wheel:

```bash
git tag 1.4.0               # same as __version__, no leading "v"
git push origin 1.4.0       # git push alone does not send tags
git ls-remote --tags origin 1.4.0   # prints one line when it is on GitHub
```

Never move or reuse a tag that has been pushed; release a new version instead.
The full steps, including the build and PyPI, are in
[RELEASE.md](https://github.com/Autobonics/bonicOS-SDK/blob/main/RELEASE.md).

## License

MIT — see [LICENSE](./LICENSE). © Autobonics Pvt Ltd.
