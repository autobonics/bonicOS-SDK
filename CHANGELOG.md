# Changelog

All notable changes to `bonicos`. This project follows
[Semantic Versioning](https://semver.org/); while on `0.x`, breaking changes
bump the minor version.

## [1.4.0] — 2026-12-29

### Added

- **The neck can follow a face.** `robot.track_faces()` turns the robot's head
  after the nearest person until `stop_tracking()` or the end of the program;
  `tracking_status()` says whether the robot can and is doing it. It needs a
  robot with face tracking; others, and the simulator, refuse.
- **`robot.tracked_faces()`**: the faces the robot sees while it tracks, from
  its own detector, so a program needs no `ai.detect_faces()` loop for them.

## [1.3.7] — 2026-12-21

(1.3.2 to 1.3.6 were builds of this that never left the development PC.)

### Added

- **Things to pick up in the simulator.** A host can hand `SimTransport`
  objects (upright cylinders, such as a small bottle), the tables they stand
  on and where the robot's hand is (`set_grasp_world`). The gripper then
  stops when its fingers touch an object round the hand, as a real servo
  stalls on what it holds, instead of closing through it; the object is
  held, moves with the hand, and stands on the table under it (or falls to
  the floor) when the gripper opens. `get_state()` and `sim_objects`
  telemetry report each object, so a host draws and marks what the
  simulator did.
- **A held object turns with the arm.** It is gripped upright; raising or
  lowering the arm after that tilts it as much, and it reports its `tilt`.
  Let go tilted more than 20°, it falls over, even over a table.
- **Things fall over in the simulator.** The hand knocks a standing object
  over when it runs into it without taking it between open jaws (gripper
  shut, object off to one side, or pushed on by the palm), the way the hand
  was moving; dropped from more than 5 cm over a table it tips over. A
  fallen object lies on the table under it or on the floor and can't be
  picked up; it reports `fellBecause` (`floor`, `tilted`, `dropped`,
  `knocked`) and `fallDir`.

### Changed

- **Held to the claw's real shape.** A hand can carry its claw's outline
  (`outline`: the edge of its cross-section with the arm level, the moving
  finger's at each angle). Then any part of the claw more than 3 mm into a
  standing object knocks it over, so the way in is only where the open jaws
  leave room, and closing on an object within 2 cm of the middle of the
  jaws pulls it snug.
  Pulled into the fixed jaw's hook, it can't be backed straight out of:
  the hook drags it over (towards the robot); a small turn first slides
  the claw off. A knocked object falls the way the hand last moved.
- **A gripper that closes on something counts as closed.** `close_grippers()`
  (and any servo command that moves a gripper) waited for the gripper to
  reach its target, so one stopped on an object it holds waited the whole
  timeout and returned False. Once the move's time is up, a gripper that
  moved at least 5° towards its target and has stayed still (within 1°) for
  0.3 s now counts as there. This applies on a robot too.

## [1.3.1] — 2026-12-21

Simulator fixes only; nothing changes on a robot.

### Fixed

- **A waypoint route that ends where it starts** (a patrol loop) finished
  at once in the simulator, without moving: arrival was measured straight to
  the last point, which is where the robot already was, and the robot's
  place on the path could jump to a last leg running past the start. It is
  now measured along the path that is left, and looked for only just ahead.
- **The camera slowed the browser simulator's motion.** Each frame from a
  browser frame provider was copied into Python one byte at a time (113 ms
  for 640 × 480), every tick the camera was on, so `rotate_angle` and
  `drive_distance` ran their control at a tenth of the rate and overshot
  (a turn there and back ended 4° off). Frames are now copied whole (1 ms).

## [1.3.0] — 2026-12-16

Sequences need robot_app with sequences (bonicos-2.x `play-sequence`); an
older robot answers those commands with an unknown-command error.
`get_distance()` works with any robot_app that sends `scan`.

### Added

- **Sequences.** `robot.play_sequence(name, speed=None, wait=True)`,
  `wait_for_sequence()`, `stop_sequence()` and `list_sequences()` play the
  motions taught in the robot's Sequences tab. The robot plays them itself.
  Also `robot.sequences.*`, `protocol.CMD_PLAY_SEQUENCE` and friends, and the
  `sequence_status` event.
- **`robot.get_distance(angle=0, width=10)`**: metres from the robot's
  centre to the nearest thing the lidar sees in a direction (0 ahead, 90
  left, -90 right, 180 behind), looking `width` degrees wide; `math.inf`
  if nothing is in range, so comparisons keep working in open space. It
  turns the scan on and waits for one, and never uses a scan from a stream
  that has stopped. It measures from the pose in the scan's own frame, so it
  is right with or without a map, and works out the lidar's mount (A2's is
  backwards and 0.103 m forward) from the scan. Readings too near to
  measure still count, so a blocked way never reads as clear; readings of
  the robot's own body don't, and a direction the body hides raises
  `SensorUnavailable` (an A2 cannot see behind itself — checked on a real
  A2 Pro). `BonicBot.simulated(lidar=...)` places the simulated lidar.
- **`SensorUnavailable`**, a `RobotError`: `get_distance()` got no scan, no
  pose to measure from, or asked about a direction the robot cannot see.
- **The simulator has a lidar.** `SimTransport` casts 360 rays at its
  obstacles ten times a second, once something turns the scan on, and sends
  the robot's `scan` event, so `get_scan()`, `get_scan_points()` and
  `get_distance()` work there. The host says where the lidar is mounted, and
  where the robot's own body is in its view, with `SimTransport(lidar={...})`.
- **The simulator plays sequences** the host hands it with
  `SimTransport.set_sequences(...)`, at real servo speed, with the same
  stopping rules as a robot.

### Fixed

- **`sensors.get_scan()` after `set_scan_enabled(False)`** turns the stream
  back on. It used to go on returning the last scan from before it stopped.
- **`drive_distance()` and `rotate_angle()` end where they were asked to.**
  They used to stop as soon as they were within 2 cm / 1 degree, at full
  speed, so every leg ended a little short and the error added up: two
  squares of `rotate_angle(90)` ended almost 6 degrees off on the simulator.
  They now slow down over the last 15 cm / 15 degrees (never under 3 cm/s /
  8 degrees/s, so a real base keeps moving) and stop at the odometry reading
  nearest the target. On the simulator the same program now ends within a
  few hundredths of a degree. On a real A2 Pro the base used to roll on
  after the stop: four 90 degree turns ended 30-40 degrees off and a 0.2 m
  drive went about 0.27 m; now it is within 3 degrees and 3 mm. A drive
  takes about a second longer.

## [1.2.2] — 2026-12-13

Found by running every method on a real A2 Pro (robot_app 2.0.0) and on the
simulator.

### Fixed

- **`robot.get_battery()` returns percent on a real robot.** A robot reports
  its charge as a 0-1 fraction, so a program read `0.74` where the simulator
  read `100.0`. A fraction is now scaled to percent, as the documentation
  always said.
- **`robot.is_moving()` is False when the robot is standing still.** A real
  robot's odometry is never exactly zero at rest, so it said `True` forever.
  Below 0.005 m/s and 0.01 rad/s the base now counts as still.
- **`robot.set_single_servo(joint, angle)` moves the joint.** It sent
  `servo_single`, which a robot and the simulator only acknowledge, so it
  silently did nothing. A joint the SDK knows now goes through the same
  command as `set_servos`. It still returns without waiting.
- **`robot.camera.pause()` and `resume()` work in a program run on the
  robot.** Frames reach those programs one request at a time and nothing
  streams, so there is nothing to pause: they return `True` and do nothing, as
  in the simulator. They raised `CommandError` before.

## [1.2.1] — 2026-11-01

### Changed

- The simulator's refusals name **bonicOS-interface**: *"cloud voices need
  bonicOS-interface, which this robot doesn't have"*, and `run_agent()`
  *"needs a robot with bonicOS-interface"*.
- The documentation for `run_agent()` and `stop_agent()` says the agent opens
  on the bonicOS-interface display.

## [1.2.0] — 2026-11-01

### Changed

- **`robot.capabilities()` names the screen fitted to the robot `interface`**
  (it was `bonicos`): `{"servos", "gripper", "docking", "interface",
  "zones"}`. The name is the same on every robot, whatever bonicOS version it
  runs. A program that read `capabilities().get("bonicos")` reads
  `capabilities().get("interface")` instead. The simulator reports it under
  the same name.
- The documentation calls the robot's interface app **bonicOS-interface**.

## [1.1.2] — 2026-10-05

### Fixed

- **`robot.health()` and `robot.capabilities()` return on a real robot.**
  Both timed out after 5 seconds with "timed out waiting for ack". A robot
  answers `health` with a message of type `health`, and the SDK only took a
  message of type `ack` or `error` as a reply. A reply is now the message
  that carries the command's id, whatever its type.

## [1.1.1] — 2026-10-05

### Fixed

- **`ai.detect_gestures` names the right hand.** `Gesture.hand` was the
  opposite of the hand shown: a left hand came back as `"Right"`, and a
  right hand as `"Left"`.

## [1.1.0] — 2026-10-01

### Changed

- **`speak()` waits until the robot has finished speaking.** The next line
  of a program now runs after the words instead of over them. It returns
  `True` once the speech has been said, `False` if it has not within
  `timeout` seconds, and raises `CommandError` with the reason if the speech
  fails part-way. Pass `wait=False` for the previous behaviour — return as
  soon as the speech is queued.

### Added

- **`speak(wait=..., timeout=...)`** and **`wait_for_speech(timeout=None)`**,
  which blocks until everything queued with `speak(wait=False)` has been
  said.
- `protocol.EVENT_SPEAK_STATUS`, `protocol.SPEAK_FINISHED` and
  `protocol.SPEAK_FAILED`: the event that ends each `speak`.
- The simulator waits for speech too, when its host reports when an
  utterance has finished playing: `set_speech_provider(provider, pending=...)`.

## [1.0.0] — 2026-09-29

### Added

- **`robot.capabilities()`** returns what the robot unit reports it was built
  with: `servos` (the servo names it has, or `None` if its build was never
  recorded), the `gripper`, `docking` and `bonicos` addons, and `zones`.
  Information only — the SDK never checks it before sending a command. The
  simulator reports the same shape.
- **`HeadMode.LOVE`** — a seventh expression.
- **`set_display_pixel(x, y, r, g, b)`** lights one LED of the A-series
  matrix, and **`set_display_frame(pixels)`** draws a whole 12 × 5 picture —
  5 rows of 12 `(r, g, b)`, or all 60 in one flat list.
  `protocol.DISPLAY_WIDTH` / `DISPLAY_HEIGHT` give the drawing area. Both
  take numpy arrays and numbers, and raise `CommandError` for a position or
  shape the robot would refuse, before sending.
- **`set_display_text(text, mode="scroll")`** takes `mode="static"` to hold
  the text still.
- `DisplayAnimation.SURPRISED` and `DisplayAnimation.CONFUSED`.

### Changed

- **Every expression is a real face**, on the A-series LED matrix and the new
  S-series display alike; `surprised` and `confused` are no longer stand-ins.
  The S display shows preset expressions only: `display_*` calls and
  `set_expression("none")` raise `CommandError` there.
- `set_expression()` sends the `emotion` command
  (`protocol.CMD_EMOTION`, replacing `CMD_HEAD_MODE`). An unknown name raises
  `CommandError` with the known names in `result["known"]`.
- **Naming a servo the robot unit does not have fails at once.** A robot that
  knows its build leaves such servos out of `joint_states`, so
  `get_servo_angles()` lists only the servos it has, and `set_servos` /
  `set_grippers` raise `CommandError` ("this robot has no leftGripper, …")
  instead of timing out.

### Removed

- The `UserWarning` for a substituted expression: every expression is a real
  face.

## [0.15.0] — 2026-09-27

### Added

- **`run_agent()` and `stop_agent()`** start and end the robot's current
  agent — the one `speak(use_agent=True)` speaks as — on the robot's display
  (BonicOS only). `run_agent()` raises `CommandError` with the reason when the
  agent can't start. `protocol.CMD_RUN_AGENT` and `protocol.CMD_STOP_AGENT`
  name the commands. The simulator refuses `run_agent()`: it has no agent.

## [0.14.0] — 2026-09-27

### Changed — breaking

- **`speak(use_agent=True)` replaces `speak(agent_id=...)`.** It speaks in
  the voice of the agent the robot is running now — organisation or its own —
  so a program no longer needs an agent id. `agent_id` is gone.

## [0.13.0] — 2026-09-26

### Added

- **`speak()` takes `language`, `rate` and `engine`.** `rate` runs 0.5–2.0
  (1.0 normal). `engine` is `"edge"` (default, on-device) or `"cloud"` (more
  languages and voices, paid from the robot's credits, BonicOS only).
  `protocol.SPEAK_ENGINES` and `protocol.SPEAK_RATE_RANGE` hold the allowed
  values.
- **`speak(agent_id=...)`** speaks in a BonicAI agent's configured voice,
  ignoring the other options (BonicOS only).
- `speak()` is audible on every robot: through the BonicOS app where fitted,
  otherwise through the robot's own English voice. API.md §7 lists every
  supported language code and voice name.

### Changed — breaking

- `speak()`'s `voice` is a cloud voice name such as `"Zephyr"` — not a full
  voice id like `"en-US-Chirp3-HD-Zephyr"` — and needs `engine="cloud"`; the
  language comes from `language`. Anything else raises `CommandError`.
- The simulator refuses the same invalid `speak()` arguments a robot does.
- `SimTransport.set_speech_provider()` calls its provider as
  `provider(text, voice, language, rate, engine)`, so a host can speak in the
  language and at the speed asked for. `engine` is always `"edge"` or
  `"cloud"`; the rest are `None` when not passed.

## [0.12.0] — 2026-09-26

### Changed — breaking

- **A refused command raises `CommandError` with the robot's reason** instead
  of returning `False`. This applies to every command method, including
  `save_location`, `goto_location`, `delete_location`, `delete_all_locations`,
  the map and nav-mode methods, the base-session methods, `shutdown`,
  `reconfig_wifi`, `speak`, `set_scan_enabled`, `subscribe`,
  `camera.pause`/`resume`, and the `head` and `arm` methods. They return
  `True` on success.
- `go_to`, `navigate_waypoints`, `goto_location`, `dock`, `undock` and the
  `wait_for_*` methods return `False` when the goal was accepted but not
  reached.
- `system.update_status()` returns `state: "unavailable"` rather than
  raising.
- **Arm and `head.look()` report missing joints.** Naming only joints the
  robot doesn't have raises `CommandError`; naming some moves the rest and
  emits a `UserWarning`. A joint name that is not a `ServoID` raises.
- `CommandError` has a `result` attribute with the robot's full reply.

### Added

- **Docking** (addon only): `save_dock`, `dock`, `undock`, `list_docks`,
  `get_docks`, `delete_dock`, `wait_for_dock`, `get_dock_status`,
  `get_dock_result`, and the `dock_status` event. On a robot without the
  docking addon, and in the simulator, they raise `CommandError`.
- `timeout` on `robot.goto_location`, `robot.navigate_waypoints` and
  `robot.reconfig_wifi`.

### Fixed

- `reconfig_wifi` waits up to 60 s for the robot to join (was 5 s).
- An explicitly named joint the robot doesn't have is no longer waited on
  until the timeout.
- In the simulator, an unreachable goal makes `go_to` return `False`, as on a
  robot.
- In the simulator, a joint the simulated robot doesn't have
  (`BonicBot.simulated(joints=...)`) is reported as unsupported, as on a
  robot, instead of as an unknown joint name.
- `reset_servos()` before the first joint reading no longer warns about
  joints the robot doesn't have.

## [0.11.0] — 2026-09-24

### Fixed

- **`ai.detect_gestures()` no longer fills the console with what looks like a
  crash.** MediaPipe's C++ half narrates itself to stderr — `Error in cpuinfo:
  prctl(PR_SVE_GET_VL) failed`, XNNPACK delegate notices, feedback-manager and
  landmark-projection warnings — and none of it can be turned off from its
  Python API, because the writes go to fd 2 directly, below anything `logging`
  or `redirect_stderr` can reach. Code Studio renders stderr as error output,
  so a working gesture program looked like a failed one; every line of that
  wall is a warning. The detector now captures fd 2 across MediaPipe's own
  calls and filters it. Filtered, not silenced: anything that is not known
  narration — a real MediaPipe error, a Python traceback — is passed straight
  through.

- **`get_camera_frame()` now works inside `run_code` on a real robot.** It
  could not before, on any board, however the robot was configured — the only
  documented way to get a frame was broken everywhere the AI features are
  meant to be used. Built-in and custom detectors (`ai.detect_*`,
  `Model.predict`) were correct; there was just no way to hand them a frame.

  The cause was architectural, not a missing dependency. `run_code`'s sandbox
  is `bwrap --unshare-net` — a network namespace holding nothing but its own
  loopback, which is not the host's. The camera link's WebRTC signaling did a
  TCP request to `127.0.0.1:8080`, which that namespace refuses (`Errno 111`).
  Installing `aiortc` did not help, and neither would moving signaling onto
  the unix socket: WebRTC *media* rides ICE, and no candidate pair between the
  two namespaces can connect, so that swaps a connection-refused for an ICE
  timeout.

  So frames now come back over the connection commands already use, via a new
  `get_camera_frame` protocol command (PROTOCOL.md §7). This needs the
  matching robot_app build; against an older one the SDK says so by name
  rather than reporting a camera fault.

- **Every acked command was losing ~100 ms to a missed wakeup.** Found while
  measuring the new camera path on a loaded A2: a frame round trip cost 333 ms
  where the socket itself answered in 228 ms. `wait_for_ack` kept `_acks`
  under a lock and signalled arrivals with a separate `threading.Event`,
  pulsed `set()` then immediately `clear()`. An ack landing in the gap between
  a caller finding it absent and that caller starting to wait left nothing
  behind — the Event was clear again by the time it was waited on — so the
  caller slept out a full 100 ms polling slice with its ack already in the
  dict.

  The gap is microseconds on an idle laptop, which is why no test caught it:
  a local server always replies before the caller waits at all. On a robot
  running the nav stack it is lost routinely, with the rx thread parsing a
  ~130 KB frame against a GIL the rclpy executor is already contending for.
  `_acks` now uses a `threading.Condition`, so the check and the wait happen
  under the lock the rx thread publishes with and the wakeup cannot be missed;
  the polling slice is gone with it. Affects every acked command, not just
  camera frames.

### Changed

- **`start_camera` picks a video path by lane.** TCP still negotiates the
  `aiortc` peer exactly as before — the browser and laptop streaming paths are
  untouched, byte for byte. A transport on a unix socket (only ever the
  on-robot runner) pulls frames in-protocol instead.

  It is the cheaper path for a frame-at-a-time caller, not a fallback:
  robot_app is already holding the camera's JPEG undecoded, so it forwards
  bytes that exist, where WebRTC would decode that JPEG, re-encode to VP8, and
  have the SDK decode it again — on a Pi already short of headroom. It also
  needs neither `aiortc` nor `av`, so camera code runs in the runner venv
  without the `[camera]` extra (`numpy` and OpenCV are already there for
  `bonicos.ai`).

- **Polling a camera faster than it publishes no longer re-sends the frame.**
  A request quotes the sequence number it already holds and is answered
  `unchanged`, with no payload and no decode — which is most calls in a
  `while True:` vision loop.

## [0.10.1] — 2026-09-22

### Fixed

- **`bonicos.ai` in the browser simulator says to use a robot.** 0.10.0's
  detectors (`detect_objects`, `detect_faces`, `detect_markers`,
  `detect_gestures`) imported numpy before checking where they were running.
  Pyodide has not loaded numpy or OpenCV, so in the simulator they died with
  `ModuleNotFoundError: No module named 'numpy'` instead of raising
  `AIUnavailable` — "AI models run on a robot, not in the simulator".
  `ai.load` was unaffected. Found by running the 0.10.0 wheel in the real
  Pyodide runtime; 0.10.0 was never uploaded to PyPI or deployed.

## [0.10.0] — 2026-09-22

### Added

- **`bonicos.ai` — computer vision on the robot.** `from bonicos import ai`
  gives frame-in functions that are independent of any robot connection
  (API.md §9.1):
  - `ai.load(name).predict(frame)` runs a model trained in the Train tab — a
    `bonic-head-v1` head on the robot's bundled MobileNetV2 backbone. Every
    head is validated before it runs: checksum, byte length against its
    layers, size caps, the backbone *build* it was trained against, and the
    preprocessing it asks for. A head that fails is refused with
    `InvalidModel` rather than allowed to predict confident nonsense.
  - Built-ins that need no training: `detect_objects` (YOLOX-nano, the 80
    COCO classes), `detect_faces` (YuNet), `detect_markers` (ArUco),
    `detect_gestures` (MediaPipe).
  - New exceptions `AIUnavailable`, `ModelNotFound`, `InvalidModel`.

  The models come from the robot image (`$BONICOS_MODELS_DIR`), and trained
  models from the program's own run (`$BONICOS_AI_MODELS`,
  `$BONICOS_AI_HEADS_DIR`) — both set by robot_app. `import bonicos.ai` loads
  no OpenCV or MediaPipe, so it is safe in the browser simulator, where every
  call raises `AIUnavailable` with a sentence saying to use a robot.

  Verified on an A Pro (RPi 4) under the runner's CPU and memory limits: a
  head built from real photos classified each correctly, including mirrored
  and resized copies; peak memory with every model loaded was 347 MB of the
  512 MB allowed.

  New `[ai]` extra (`numpy`, `opencv-python-headless`) for use off the robot.
  mediapipe is deliberately not in it: the robot pins 0.10.18, because 1.x
  crashes on a Raspberry Pi 4.

  Minor rather than patch: a new public module and new exceptions.

## [0.9.0] — 2026-09-15

### Added

- **Unix-socket transport.** `BonicBot()` now resolves `$BONICOS_UDS` before
  `$BONICOS_HOST`, and `WebSocketTransport` takes a `uds=` path that switches
  the same wire protocol onto `websockets.sync.client.unix_connect`. Nothing
  about the protocol changes — only the connect call.

  This is what makes the on-robot `run_code` runner work in the container.
  Its sandbox runs with no network namespace at all (`bwrap --unshare-net`),
  so `127.0.0.1:8080` has no loopback to resolve on; a unix socket is a
  filesystem object, so one bind-mounted socket reaches robot_app while
  everything else — the LAN, the internet, and bonic-host's API on
  `127.0.0.1:8090`, which owns wifi, power-off and image installs — stays
  unreachable. Verified end-to-end on an A2 (aarch64, privileged container):
  `unix_connect` → uvicorn UDS → FastAPI `/ws`, inside `bwrap --unshare-net`,
  with `?robotId=` preserved.

  Minor rather than patch because `WebSocketTransport.__init__` grew a
  keyword — any test double standing in for it needs `uds=None` in its
  signature.

  An explicit `BonicBot(host=...)` still wins over an ambient `$BONICOS_UDS`:
  naming a host is a deliberate override. Note it will not resolve from
  inside the runner sandbox, which is exactly the mistake the env vars exist
  to prevent.

## [0.8.1] — 2026-09-15

### Fixed

- **`look_right()` turns right.** It sent `neckYaw=-45`, and `look_left()`
  sent `+45` — backwards, verified against hardware. Both flipped: right is
  now positive, left is negative. If your code called `set_neck()` directly
  with an angle copied from watching which way `look_left`/`look_right`
  turned, that angle now points the opposite way — the shorthands did, and
  still do, but in the other direction.

  **Released as a distinct version rather than folded into 0.8.0**, even
  though nothing had shipped: the 0.8.0 wheel had already been built and
  fetched into a running browser tab (`bonicAI-frontend/public/pyodide/`,
  cached `immutable` — see `next.config.ts`, which relies on exactly this:
  the wheel's version is the only thing that busts that cache). Rebuilding
  `bonicos-0.8.0-py3-none-any.whl` in place with different bytes, same
  filename, is the one thing that comment says not to do — a tab that had
  already loaded it would keep the old, still-backwards behavior forever, no
  matter what shipped afterward under that name. 0.8.0 is left as originally
  built; this fix needed a URL that hadn't been cached yet.

## [0.8.0] — 2026-09-15

### Added

- **`system.update_status()` and `system.get_update_status()`**, and the
  `update_progress` telemetry event behind them. An install triggered by the
  robot's host is minutes long, with no reply until it finishes, so there was
  previously no way to find out what happened. The robot now pushes the phase
  and the pull percentage while it downloads, and — because the install
  replaces the process doing the pushing — replays the outcome (`last_update`:
  installed, or rolled back, and why) to whatever connects afterwards.

- **`system.shutdown()`** — power the robot off, latch and all. `robot_app`
  has answered `shutdown` since the power-manager work landed and the SDK had
  no way to send it, so a program could restart the ROS stack but not the
  machine under it.

### Changed

- **`health()` is documented as the shape it actually returns** —
  `cpu_percent` / `ram_percent` / `disk_percent` / `temps`, not `cpu` / `ram`
  / `temp`, and with no container status: `robot_app` stopped updating itself,
  so the host owns that now and `update_status()` answers it. No code change
  — `health()` always returned the robot's dict verbatim — but `API.md`,
  `PROTOCOL.md` and the simulator all described the old one, and the
  simulator *served* it, which is the version that could be tested against and
  still break on hardware.

- **`protocol.ELBOW_RANGE_DEG`'s A-series max is 45, not 50.** `bonicbot-a2-ros`
  `6098b2d` had already re-signed its URDF to `0..0.785` rad (0..45°) as part
  of the sign flip; rather than widen the URDF to the SDK's old 50°, the
  firmware's A-series limit (`servo_config.cpp`, `SERVO_MAX_LIMITS[4]/[11]`)
  was brought down to 45 to match, and the SDK follows. One number now, not
  two that disagreed. **Breaking**: `move_left_arm(shoulder=60, elbow=50)` on
  an A series, which used to reach 50°, now clamps at the URDF's 45° through
  the ROS path (the SDK itself does not clamp) — update any saved sequence
  or worksheet holding an A-series elbow angle above 45.

### Fixed

- **The simulator no longer answers `update_status` with a bare `{"ok": True}`.**
  It reports `state: "unavailable"` — the same thing a real robot says when no
  bonic-host answers — so `update_status()["state"]` is readable everywhere
  instead of raising `KeyError` only under simulation. `shutdown()` likewise
  returns `False` there rather than acking a poweroff that cannot happen.

- **`MockTransport` stopped serving a `features` map in `auth_result`.**
  Capability gating was removed in 0.5.0 and the robot has not sent one since;
  the mock kept teaching tests a shape that no longer exists.

- **The elbow sign-flip caveat now matches the two ROS workspaces.** 0.7.0 said
  both URDFs still declared the old negative range; `bonicbot-a2-ros` `6098b2d`
  has since re-signed `body.xacro` to `0..0.785` and negated the axis, so on an
  A2 a positive elbow bends the arm and the warning had inverted into a lie —
  it told A2 users the elbow would not move at all. `bonicOS-m1-ros` is still
  on `-1.9199..0.0`, so the warning stands there and now says so specifically.

## [0.7.0] — 2026-09-06

The head is real. `bonicOS-robot-app` grew the face-matrix path, and
`bonicOS-firmware` flipped the elbow's sign — this release catches the SDK up
to both.

### Added

- **The head expression and LED matrix API is live on A series.** API.md §6 was
  a documented no-op ("all 🔌 stub in v1"); `bonicOS-robot-app` now packs the
  `CMD_MATRIX_ACTION` body and publishes it to the ros2_control plugin, which
  forwards it to the ESP. No SDK method changed name or signature — they were
  always sending real commands — but they now do something. Needs the base
  stack up, since the plugin owns `/dev/esp`.
- `look()` takes a keyword-only `duration` (seconds). `speed` is still accepted
  positionally so the published signature keeps working, but the robot ignores
  it: ros2_control position groups take a time, not a rate.
- **`DisplayAnimation`** (exported from `bonicos`) names the fifteen animations
  the matrix can play — `rainbow_wave`, `fire`, `plasma`, `matrix_rain`,
  `battery`, the four faces, and the rest. `set_display_animation()` takes a
  member, a bare string, or a raw firmware index for anything the enum has not
  named yet. Values mirror `robot_app`'s `ANIMATION_MODES`, which mirrors the
  firmware enum; a test pins them together.
- **`protocol.ELBOW_RANGE_DEG`**, and the note explaining why it exists.

### Fixed

- **`look(pan=30)` asked the robot for 30 radians.** `head.look()` forwarded its
  arguments to the wire unconverted while API.md §5 promises degrees at the API
  boundary — `arm.set_neck()` converts, `head.look()` did not. Harmless while
  the server was a stub; a 1718° neck command the moment it wasn't. Now
  converted here, like every other angle in the SDK.
- **`look()` reported success for motion that never happened.** Asking for
  `tilt` alone on an A2 — which fits neck yaw but no neck pitch — returned
  `True`. It now returns `False` when the robot drove none of the axes asked
  for, and `True` when at least one moved.
- **A refused display command threw away the robot's reason.** "No LED matrix
  on this series" and "the base stack is down" come back as `ok: False` plus an
  `error` inside a NORMAL ack, not a protocol-level error, so nothing raised
  and the caller was left with a bare `False`. The sentence is now re-raised as
  a `UserWarning` — when the panel stays dark, it is the whole diagnosis.

### Changed

- `set_expression()` raises a `UserWarning` when the robot substitutes an
  expression it has no face for. Firmware has no `surprised` or `confused`
  face; those show a heart and a colour effect. The call still succeeds — the
  warning is so nobody builds material around a face the robot cannot make.
- **Elbow angles are positive now.** bonicOS-firmware `678dc38` inverted the
  elbow servo range: it ran −50..0 (A), −90..0 (S), −110..0 (M) and now runs
  0..50 / 0..90 / 0..110, with 0 still the arm straight. The motion is
  unchanged; the sign that describes it is not. Docs, examples and tests
  throughout the SDK now use positive elbow angles.

  **This is a silent break for anything holding a stored negative elbow
  angle** — a saved sequence, a worksheet, an old snippet. It does not error;
  it clamps at 0, so the arm simply never bends and
  `move_left_arm(shoulder=60, elbow=-30)` now means "hold the arm straight".
  The SDK deliberately does not clamp or rewrite user angles (PROTOCOL.md
  §3.1 — the ESP and the URDF enforce their own limits), so this cannot be
  fixed for you at the SDK boundary. Update the stored values.

  **Known gap, outside this repo: the ROS lane has not caught up.** Both URDFs
  still declare the old range (`bonicbot-a2-ros` `body.xacro`
  `lower="-0.873" upper="0"`, `bonicOS-m1-ros` `lower="-1.9199" upper="0.0"`).
  ros2_control clamps to the URDF, so on a Pro robot a positive elbow is
  clamped to 0 by ROS and a negative one is clamped to 0 by the ESP — the
  elbow does not move through the ROS path either way until those two files
  are re-signed.

## [0.6.0] — 2026-09-04

Catch-up with `bonicOS-robot-app`'s `dev-ma-01-unify-robot-series` merge, which
made the A2 a first-class series alongside the M1.

### Fixed

- **Arm, neck and gripper commands returned `False` on A2 while working.**
  `move_left_arm()`, `set_neck()` and `reset_servos()` expanded each command to
  the full 18-actuator M1 joint group, then waited for every joint in it to
  reach its target. An A2 fits 7 of those 18, and a joint that doesn't exist
  never reports a position, so the call timed out after 5s and reported failure
  even though the arm had moved correctly. Commands and convergence waits are
  now scoped to the joints the robot actually reports in `joint_states` — the
  one honest answer to "what does this robot have", and robust to per-robot
  fitment rather than just to the three series.
- **`open_grippers()` / `close_grippers()` always returned `False`.** They
  commanded ±90°, a range that exists on no robot: the gripper travels −45°..60°
  on A/S and −60°..60° on M. The URDF clamped the command, then `wait=True` sat
  waiting for an angle the joint physically cannot reach. Now +60°/−45°, valid
  on every series. (Cross-checked against `bonicOS-firmware`'s actuator
  registry and both series' URDFs.)
- **The SDK no longer sends `0.0` for a joint it has never seen.** Filling a
  group from the joint table meant unrequested joints were commanded to zero,
  walking straight past the robot's own guard against exactly that — it refuses
  to guess `0.0` because an unrequested joint snapping to zero is a hazard on
  hardware.
- `servo_command`'s `unsupported` reply field (a real registry joint this robot
  doesn't fit, as distinct from `unknown`, which isn't a registry joint at all)
  is now honoured when deciding what to wait for.
- **Simulator: every navigation goal that needed a turn was unreachable.**
  `SimTransport`'s pure pursuit measured its lookahead from a fixed path
  vertex, and the planner emits as few as two points for a clear run — so the
  carrot never moved and the robot orbited it at its ~0.24 m turning radius
  until the caller's timeout. Measured: a goal at (1.0, 0.8) left the robot
  circling near the origin indefinitely, while (1.0, 0.0) succeeded, because
  with no heading error the orbit degenerates to a straight line. The lookahead
  is now taken from the robot's projection onto the path, which also makes the
  result independent of how often the sim is ticked — `wait_for_goal` spins
  without sleeping, so the controller had been sensitive to that. Affected
  `go_to`, `navigate_waypoints` and `goto_location` alike, in the browser
  simulator students use.

### Added

- **Named locations are real.** `save_location` / `goto_location` /
  `list_locations` / `delete_location` / `delete_all_locations` were stubs and
  are now live on the robot. Locations are **map-scoped**, so all of them take
  an optional `map=`; `save_location` gained `x`/`y`/`theta` for saving a point
  picked on a map rather than the robot's current pose. New
  `nav.get_locations()` returns the full `{name, x, y, theta}` records.
  `SimTransport` implements these too, rather than acking and forgetting.
- `sensors.get_scan()`, `get_scan_points()` and `set_scan_enabled()` for the
  new on-demand `scan` telemetry event (map-frame, downsampled; off by default
  because 10 Hz of ~1000 ranges isn't worth carrying unwatched).
- `camera.pause()` / `camera.resume()` — stop the robot encoding video nobody
  is watching (~32% of a core on a real A2) without tearing down the track.
- `system.start_base_session()` / `stop_base_session()`. These matter because
  robot_app no longer autostarts the base stack on real hardware: a robot that
  booted with no stack previously had no way back short of SSH.

### Changed

- `nav.list_locations()` returns names, extracted from the record dicts the
  server actually sends (same treatment `list_maps()` already had). It
  previously passed the raw list through, which only looked correct because the
  stub always returned `[]`.
- `nav.goto_location(..., wait=False)` returns the ack's `ok` instead of an
  unconditional `True`, so a refused location (missing, or on the wrong map)
  is not reported as a started goal.
- Documentation: `restart_base_session` is no longer described as gated on a
  `session_control` feature flag — capability gating was removed from robot_app
  and that flag no longer exists.

## [0.2.0] — unreleased

### Removed — breaking

- **`FeatureUnavailable` is gone.** A robot that cannot perform a command now
  replies with an ordinary error, which the SDK raises as `CommandError` with
  the robot's own explanation. Replace `except FeatureUnavailable` with
  `except CommandError`.

  ```python
  # before
  try:
      robot.go_to(1.0, 2.0)
  except FeatureUnavailable:
      ...

  # after
  try:
      robot.go_to(1.0, 2.0)
  except CommandError as exc:
      print(exc.reason)   # e.g. "this robot has no navigation (no lidar)"
  ```

- **`robot.features` is gone.** The handshake carries identity only
  (`robot_id`, `series`, `cameras`) and no longer advertises capability. There
  is no `robot.model`, `robot.variant`, `robot.is_pro` or `robot.joints`
  either. What each model supports is documented in
  [API.md](./API.md) — every section carries an **On Lite** line. To discover
  which actuators a robot actually has at runtime, use `get_servo_angles()`,
  which reports exactly the fitted set.

### Changed

- **`robot_id` is now optional everywhere.** `BonicBot("192.168.1.50")` is a
  complete call — `host` alone identifies a robot. Passing `robot_id` still
  works and does two things: it acts as a wrong-robot guard at handshake time
  (the connection is refused on a mismatch, which catches a stale IP after a
  DHCP change), and it narrows mDNS discovery when no `host` is given. Code
  that previously *had* to pass `robot_id` keeps working unchanged.
- Connecting no longer raises `ConnectionError("robot_id is required")`.

### Added

- **`BonicBot.simulated(joints=[...])`** — simulate a robot built with fewer
  than the full 18 actuators, since servo count is a per-robot build option:

  ```python
  robot = BonicBot.simulated(joints=["leftElbow", "neckYaw"])
  robot.get_servo_angles().keys()   # only those two
  ```

  Joints that are valid but not fitted are reported `unknown`, so
  `set_servos(wait=True)` fails fast instead of blocking until timeout.

### Fixed

- A server that closes the connection during the handshake (for example on a
  `robot_id` mismatch) now raises an error naming the actual cause, instead of
  misreporting it as `"timed out waiting for auth_result"` after the full
  timeout elapsed.
- Precise motion and the drive keepalive no longer fail on single-threaded
  hosts (Pyodide's default WASM build). The precise-motion queue runs inline
  there, so `block=False` behaves synchronously on those hosts.

### Known limitation

Naming a joint the robot does not physically have is the one failure with no
error: `set_servos(wait=True)` waits for a joint that will never move and times
out. Use `get_servo_angles()` to see the fitted set.

## [0.1.1] — 2026-08-10

- Python requirement lowered to **3.10+** to match Ubuntu 22.04 (ROS Humble's
  target OS), which every bare-metal robot runs.
- `websockets` moved from the optional `native` extra to a base dependency, so
  `pip install bonicos` produces a package that can actually connect.
- Documentation clarifications around simulation navigation and the arm
  movement API.

## [0.1.0] — 2026-08-10

Initial release: `BonicBot` client with motion, precise motion, navigation and
mapping, arms/grippers/neck, head expression and display, speech, sensors and
telemetry, camera, and system controllers; WebSocket and simulation transports;
optional `camera` and `discovery` extras.
