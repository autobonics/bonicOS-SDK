"""Sequences (API.md §7a): taught motions, played by the robot itself."""

from __future__ import annotations

import time
from typing import TYPE_CHECKING, Any, Dict, List, Optional

from .. import protocol
from ..exceptions import CommandError
from ._base import ControllerBase

if TYPE_CHECKING:
    from ..robot import BonicBot


class SequenceController(ControllerBase):
    #: Waiting for a sequence allows its length plus this: the move to its
    #: first pose (at most 3 s) and a margin.
    _WAIT_MARGIN_S = 10.0
    #: ``play_sequence`` may look the name up in the cloud first (≤3 s).
    _PLAY_ACK_TIMEOUT_S = 8.0

    def __init__(self, robot: "BonicBot") -> None:
        super().__init__(robot)
        #: The last sequence started and not yet known to have ended.
        self._play_id: Optional[str] = None
        self._deadline = 0.0

    def list_sequences(self) -> List[Dict[str, Any]]:
        """The sequences saved on this robot: ``[{"name", "id", "speed",
        "duration"}]``, by name. ``speed`` is the one saved with it and
        ``duration`` how many seconds it lasts at that speed."""
        result = self._command({"type": protocol.CMD_LIST_SEQUENCES})
        out = []
        for seq in result.get("sequences") or []:
            speed = seq.get("speed") or 1.0
            duration_ms = seq.get("durationMs") or 0
            out.append({
                "name": seq.get("name", ""),
                "id": seq.get("id", ""),
                "speed": speed,
                "duration": round(duration_ms / 1000 / speed, 2),
            })
        return out

    def play_sequence(
        self,
        name: str,
        speed: Optional[float] = None,
        *,
        wait: bool = True,
        timeout: Optional[float] = None,
    ) -> bool:
        """Play one of the robot's sequences, by name (case doesn't matter)
        or id, and wait until it has finished.

        It plays at the speed saved with it; ``speed`` (0.5 to 2.0, 1.0 as
        recorded) overrides that for this time only. The robot first moves to
        the sequence's first pose, then plays it, and stays in its last pose.

        Returns ``True`` once it has played to the end, ``False`` if it was
        stopped early — :meth:`stop_sequence`, another sequence, or a servo
        command or drive moving what it was moving — or is still playing
        after ``timeout`` seconds (by default its length plus a margin). With
        ``wait=False`` it returns as soon as the robot has started it, and the
        program carries on while it plays; :meth:`wait_for_sequence` waits
        for it later. A sequence stops when the program ends.

        Raises :class:`~bonicos.CommandError` with the robot's reason if it
        can't play — no sequence of that name on the robot (it says which it
        has), two of that name, or the robot not ready to move.
        """
        payload: Dict[str, object] = {"type": protocol.CMD_PLAY_SEQUENCE, "name": name}
        if speed is not None:
            payload["speed"] = speed
        result = self._command(payload, timeout=self._PLAY_ACK_TIMEOUT_S)
        self._play_id = result.get("play_id")
        self._deadline = (
            time.monotonic() + float(result.get("duration_s") or 0.0) + self._WAIT_MARGIN_S
        )
        if not wait:
            return True
        return self.wait_for_sequence(timeout)

    def wait_for_sequence(self, timeout: Optional[float] = None) -> bool:
        """Block until the sequence last started with :meth:`play_sequence`
        has ended. ``True`` if it played to its end (at once if none is
        playing), ``False`` if it was stopped early or is still playing after
        ``timeout`` seconds. Raises :class:`~bonicos.CommandError` if it
        failed."""
        play_id = self._play_id
        if play_id is None:
            return True
        deadline = self._deadline if timeout is None else time.monotonic() + timeout
        while True:
            event = self._latest(protocol.EVENT_SEQUENCE_STATUS)
            if event is not None and event.get("play_id") == play_id:
                self._play_id = None
                status = event.get("status")
                if status == protocol.SEQUENCE_FAILED:
                    raise CommandError(
                        protocol.CMD_PLAY_SEQUENCE,
                        event.get("error") or "the robot couldn't play that sequence",
                        event,
                    )
                return status == protocol.SEQUENCE_FINISHED
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return False
            self._transport.wait_for_update(min(remaining, 1.0))

    def stop_sequence(self) -> bool:
        """Stop the sequence playing. ``True`` if one was."""
        result = self._command({"type": protocol.CMD_STOP_SEQUENCE})
        return bool(result.get("stopped"))
