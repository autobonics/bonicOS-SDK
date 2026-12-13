"""The transport — plain Python, background receive thread.

This is the only way the SDK reaches a robot, whether it runs on a
developer's laptop, inside the on-robot runner (``host="127.0.0.1"``), or
anywhere else on the robot's LAN. Video is the one exception and it is
invisible: :meth:`WebSocketTransport.start_camera` brings up a WebRTC peer
behind the scenes over TCP (``_camera_link.py``), and pulls frames over this
same socket when the transport is on a unix socket (``_camera_snapshot.py``),
where the runner's network-less sandbox rules WebRTC out entirely.

A background thread iterates the socket and rebinds the latest value per
event under the GIL, plus a couple of ``threading.Event``s to let
synchronous callers block without spinning — which is what keeps the public
API blocking and ``async``-free.

``websockets`` is imported lazily, inside :meth:`WebSocketTransport.connect`
only — never at module import time. It is a base dependency, so it is
always installed; the lazy import is about keeping ``import bonicos``
cheap, not about it being absent.
"""

from __future__ import annotations

import json
import threading
import time
import urllib.parse
from typing import Any, Dict, Optional

from .. import protocol
from ..exceptions import ConnectionError as BonicConnectionError
from ..exceptions import RobotDisconnected
from . import base


class WebSocketTransport:
    """Talks the ``bonicos`` wire protocol over a plain WebSocket.

    Connects to ``ws://<host>:<port>/ws`` (PROTOCOL.md §1), or
    ``ws://<host>:<port>/ws?robotId=<robot_id>`` when ``robot_id`` is given —
    the same URL shape regardless of which process hosts it
    (`bonicOS-robot-app` on Pro, bonicOS-interface on Lite).

    ``uds`` switches the same protocol onto a **unix domain socket** instead
    of TCP. That is what the on-robot ``run_code`` runner uses: its sandbox
    has no network namespace at all (``bwrap --unshare-net``), so there is no
    loopback for ``127.0.0.1:8080`` to resolve on — but a unix socket is a
    filesystem object, so a single bind-mounted socket reaches robot_app
    while everything else stays unreachable. Nothing about the wire protocol
    changes; only the connect call does — and, because the same namespace
    rules a WebRTC peer out, which video path ``start_camera`` picks.
    """

    def __init__(
        self,
        host: str,
        *,
        robot_id: Optional[str] = None,
        port: int = 8080,
        token: Optional[str] = None,
        uds: Optional[str] = None,
    ) -> None:
        self._host = host
        self._port = port
        self._uds = uds
        self._robot_id = robot_id
        self._token = token or ""

        self._ws: Any = None
        self._connection_closed_exc: Any = Exception
        self._rx_thread: Optional[threading.Thread] = None

        self._id_counter = 0
        self._id_lock = threading.Lock()

        self._latest: Dict[str, dict] = {}
        self._event_log: Dict[str, list] = {}
        self._event_log_lock = threading.Lock()
        self._update_event = threading.Event()
        # Monotonic count of telemetry dispatches, so wait_for_update() can
        # poll "did anything land since I started" instead of relying solely
        # on the Event pulse — see wait_for_update's docstring for why.
        self._update_seq = 0

        self._acks: Dict[int, dict] = {}
        # A Condition, not a lock plus an Event pulsed with set()/clear():
        # that pulse is lost on anyone who hasn't reached wait() yet, and the
        # waiter then sleeps out its whole slice with the ack already sitting
        # in the dict. Measured on a loaded A2, that cost ~100 ms on top of
        # every acked command — a third of the time a `run_code` vision loop
        # spent per frame. A Condition publishes and waits under one lock, so
        # the wakeup cannot be missed and the waiter needs no polling slice
        # at all. (wait_for_update has the same hazard by construction and
        # keeps its slices: it waits on "anything arrived", which no single
        # notify corresponds to.)
        self._acks_cv = threading.Condition()
        # Ids of the commands sent and not yet answered. What makes a message
        # a reply is that it carries one of these, not what its `type` says:
        # `health` is answered with `type: "health"`.
        self._awaiting: set = set()

        self._auth_event = threading.Event()
        self._auth_result: Dict[str, Any] = {}
        self._auth_error: Optional[str] = None

        self._closed_code: Optional[int] = None
        self._disconnected = threading.Event()

        self._camera: Any = None  # NativeCameraLink, created on first use

    # --- Transport protocol ------------------------------------------------

    #: Video works on both lanes — a WebRTC peer over TCP, frames pulled
    #: in-protocol over a unix socket (start_camera picks). Commands and
    #: telemetry stay on the WebSocket regardless.
    supports_camera = True

    def connect(self, timeout: float = 10.0) -> dict:
        import websockets.sync.client as ws_sync_client
        from websockets.exceptions import ConnectionClosed

        self._connection_closed_exc = ConnectionClosed

        url = self._build_url()
        try:
            if self._uds is not None:
                # `uri` still carries the path and query the server routes on
                # (``/ws?robotId=``) — only the underlying socket differs, so
                # robot_app sees an identical request either way. Available in
                # websockets >= 12.0, which is this package's floor pin.
                self._ws = ws_sync_client.unix_connect(
                    self._uds, uri=url, open_timeout=timeout
                )
            else:
                self._ws = ws_sync_client.connect(url, open_timeout=timeout)
        except Exception as exc:  # noqa: BLE001 - surfaced as our own type
            raise BonicConnectionError(f"failed to connect to {url}: {exc}") from exc

        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._rx_thread.start()
        self._register_shutdown_hook()

        try:
            self.send(
                {
                    "type": protocol.TYPE_AUTH,
                    "token": self._token,
                    "protocol_version": protocol.PROTOCOL_VERSION,
                }
            )
        except RobotDisconnected:
            # The server closed the socket before we could even send auth
            # (e.g. an immediate robotId-mismatch close). The rx thread will
            # shortly notice the same closure and pulse _auth_event, so fall
            # through to the same close-code handling below instead of
            # raising here.
            pass

        if not self._auth_event.wait(timeout):
            self.close()
            raise BonicConnectionError("timed out waiting for auth_result")

        if not self._auth_result:
            # _auth_event is also pulsed by _rx_loop's finally block on any
            # disconnect, so reaching here without a timeout can still mean
            # the server closed the socket before ever sending auth_result
            # (e.g. an immediate robotId-mismatch close) rather than a
            # successful handshake — check that before trusting the empty
            # result.
            code = self._closed_code
            self.close()
            if code == protocol.CLOSE_CODE_WRONG_ROBOT:
                raise BonicConnectionError(
                    f"server closed the connection ({protocol.CLOSE_CODE_WRONG_ROBOT}):"
                    f" robotId {self._robot_id!r} does not match this robot"
                )
            raise BonicConnectionError(
                "connection closed before auth completed"
                + (f" (code {code})" if code is not None else "")
            )

        if self._auth_error is not None:
            raise BonicConnectionError(self._auth_error)

        return dict(self._auth_result)

    def send(self, msg: dict) -> int:
        with self._id_lock:
            self._id_counter += 1
            cmd_id = self._id_counter

        payload = dict(msg)
        if payload.get("type") not in protocol.UNACKED_COMMANDS:
            payload["id"] = cmd_id

        if self._ws is None:
            raise RobotDisconnected("not connected")
        if "id" in payload:
            # Before the send, so a reply that arrives at once is expected.
            with self._acks_cv:
                self._awaiting.add(cmd_id)
        try:
            self._ws.send(json.dumps(payload))
        except self._connection_closed_exc as exc:
            raise RobotDisconnected("connection closed") from exc

        return cmd_id

    def read_telemetry(self) -> dict:
        return dict(self._latest)

    def wait_for_update(self, timeout: float = 1.0) -> bool:
        """Block until the next telemetry frame arrives, or time out.

        Polls ``_update_seq`` in short slices rather than a single
        ``Event.wait(timeout)``: the rx thread pulses ``_update_event``
        (``set()`` immediately followed by ``clear()``) per message, which a
        caller that hasn't reached its ``wait()`` yet can miss entirely — a
        real missed-wakeup race, not just a theoretical one (reproduced:
        ``auth_result`` immediately followed by a telemetry push landed its
        pulse before the caller's first ``wait_for_update()`` call, which
        then blocked for the full timeout despite the data already sitting
        in ``_latest``). Re-checking the counter every slice caps a missed
        pulse's cost at one slice instead of the whole timeout.
        """
        seen = self._update_seq
        deadline = time.monotonic() + timeout
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0 or self._disconnected.is_set():
                return False
            self._update_event.wait(min(remaining, 0.1))
            if self._update_seq != seen:
                return True

    def wait_for_ack(self, cmd_id: int, timeout: float = 5.0) -> dict:
        deadline = time.monotonic() + timeout
        with self._acks_cv:
            while cmd_id not in self._acks:
                # Checked inside the same lock the rx thread publishes under,
                # so an ack that lands between the check and the wait is
                # impossible rather than merely unlikely.
                if self._disconnected.is_set():
                    raise RobotDisconnected(
                        f"connection closed while waiting for ack of command {cmd_id}"
                    )
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise BonicConnectionError(
                        f"timed out waiting for ack of command {cmd_id}"
                    )
                self._acks_cv.wait(remaining)
            return self._acks.pop(cmd_id)

    def start_camera(self, cameras: list) -> None:
        """Bring up the video path behind the scenes (idempotent).

        Two implementations, chosen by which socket this transport is on, and
        the caller sees neither:

        * **TCP** (a laptop, the LAN) — a real WebRTC peer
          (``_camera_link.py``). Continuous media, VP8 deltas, the right
          shape for anything watching a stream over a network.
        * **unix socket** (``run_code`` on the robot) — frames pulled over
          this WebSocket (``_camera_snapshot.py``). The sandbox there is
          ``bwrap --unshare-net``, whose network namespace holds only its own
          loopback, so a WebRTC peer has no route to robot_app for signaling
          *or* media and no ICE candidate pair that can connect. The socket
          is the only thing that crosses, so frames come back in-protocol.

        Commands and telemetry keep flowing over this WebSocket either way.
        """
        if self._camera is None:
            if self._uds is not None:
                from ._camera_snapshot import SnapshotCameraLink

                self._camera = SnapshotCameraLink(self)
            else:
                from ._camera_link import NativeCameraLink

                self._camera = NativeCameraLink(self._host, self._port)
        self._camera.start(cameras)

    def camera_is_pulled(self) -> bool:
        """True on the unix socket (``run_code`` on the robot), where frames
        are pulled one request at a time (``_camera_snapshot.py``) and no
        stream is being encoded for this program."""
        return self._uds is not None

    def stop_camera(self) -> None:
        if self._camera is not None:
            self._camera.stop()
            self._camera = None

    def read_frame(self, camera: Optional[str] = None) -> Optional[base.Frame]:
        if self._camera is None:
            return None
        return self._camera.read_frame(camera)

    def drain_events(self, event_type: str) -> list:
        """Every buffered message of ``event_type`` since the last drain.

        Not part of the formal :class:`~bonicos.transports.base.Transport`
        protocol (:mod:`bonicos.transports.base` lists no such method) — an extra a
        controller can reach for when it needs every message of a
        fast-moving ``ASYNC_EVENTS`` type rather than just the last-value
        snapshot ``read_telemetry()`` gives. Mirrors the
        ``self._events.append(msg)`` branch in this module's ``_rx_loop``.
        """
        with self._event_log_lock:
            events = self._event_log.get(event_type, [])
            self._event_log[event_type] = []
        return events

    def _register_shutdown_hook(self) -> None:
        """Close the socket during interpreter shutdown, so a script that
        never calls close() still exits.

        Without this, it does not. ``websockets.sync`` runs its reader in a
        thread created WITHOUT ``daemon=True``
        (``websockets.sync.connection.Connection.__init__``), and that thread
        only returns when the socket closes — so CPython's shutdown blocks
        joining it, forever, after the user's last line has run. A program
        that connects, prints, and ends therefore hangs instead of exiting.
        On the robot that means every run sits until the ``run_code``
        wall-clock timeout; on a laptop it means Ctrl-C.

        ``threading._register_atexit``, not ``atexit.register``: CPython joins
        non-daemon threads BEFORE running ``atexit`` handlers, so an atexit
        hook is reached only after the hang it was meant to prevent. The
        threading hook runs first, which is the whole reason it exists.
        Measured, in that order, rather than assumed.

        Private API, so it is guarded — an interpreter without it falls back
        to atexit, which at least still closes the socket on the paths where
        something else already ended the reader.
        """
        hook = getattr(threading, "_register_atexit", None)
        if hook is None:
            import atexit

            hook = atexit.register
        try:
            hook(self._close_quietly)
        except Exception:  # noqa: BLE001 - shutdown hygiene is never fatal
            pass

    def _close_quietly(self) -> None:
        try:
            self.close()
        except Exception:  # noqa: BLE001 - interpreter is going down anyway
            pass

    def close(self) -> None:
        self.stop_camera()
        if self._ws is not None:
            try:
                self._ws.close()
            except Exception:  # noqa: BLE001 - best-effort on the way out
                pass
        if (
            self._rx_thread is not None
            and self._rx_thread is not threading.current_thread()
        ):
            self._rx_thread.join(timeout=2.0)
        self._ws = None

    # --- background receive thread -----------------------------------------

    def _build_url(self) -> str:
        # Over a unix socket there is no host to name; `localhost` is just the
        # Host header the server ignores. The path and query are what matter.
        authority = "localhost" if self._uds is not None else f"{self._host}:{self._port}"
        if self._robot_id is None:
            return f"ws://{authority}/ws"
        query = urllib.parse.urlencode({"robotId": self._robot_id})
        return f"ws://{authority}/ws?{query}"

    def _rx_loop(self) -> None:
        try:
            for raw in self._ws:
                try:
                    msg = json.loads(raw)
                except (ValueError, TypeError):
                    continue
                self._dispatch(msg)
        except self._connection_closed_exc as exc:
            self._closed_code = getattr(getattr(exc, "rcvd", None), "code", None)
        finally:
            self._disconnected.set()
            self._auth_event.set()  # unblock connect() if still waiting
            # _disconnected is set first, so every waiter woken here sees it
            # and raises RobotDisconnected instead of waiting out its timeout.
            with self._acks_cv:
                self._acks_cv.notify_all()
            self._update_event.set()
            self._update_event.clear()

    def _dispatch(self, msg: dict) -> None:
        msg_type = msg.get("type")

        if msg_type == protocol.TYPE_AUTH_RESULT:
            self._auth_result = msg
            if not msg.get("ok", True):
                self._auth_error = msg.get("error", "authentication failed")
            self._auth_event.set()
            return

        # A reply: an `ack` or `error`, or anything else that carries the id
        # of a command this client is waiting on. Checked before the event
        # types below, because a reply may share its `type` with one.
        cmd_id = msg.get("id")
        with self._acks_cv:
            awaited = isinstance(cmd_id, int) and cmd_id in self._awaiting
            is_reply = awaited or msg_type in (protocol.TYPE_ACK, protocol.TYPE_ERROR)
            if is_reply and cmd_id is not None:
                self._awaiting.discard(cmd_id)
                self._acks[cmd_id] = msg
                self._acks_cv.notify_all()
        if is_reply:
            return

        if msg_type in protocol.TELEMETRY_EVENTS or msg_type in protocol.ASYNC_EVENTS:
            self._latest[msg_type] = msg  # atomic rebind under the GIL
            if msg_type in protocol.ASYNC_EVENTS:
                with self._event_log_lock:
                    self._event_log.setdefault(msg_type, []).append(msg)
            self._update_seq += 1
            self._update_event.set()
            self._update_event.clear()
            return

        # Unknown message type: ignore rather than fail the rx thread, so a
        # forward-compatible server addition never breaks an older SDK.
