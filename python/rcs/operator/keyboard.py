"""Keyboard keys for the teleop commands, shared by the operators of devices without buttons of their own.

`KeyboardCommands` listens to the keyboard of the desktop session through pynput and turns key presses into
`TeleopCommands`. An operator creates one, returns `consume()` from its `consume_commands` and calls `close()`
when it closes.
"""

import copy
import logging
import threading
from dataclasses import dataclass

from rcs.operator.interface import TeleopCommands

# pynput raises an ImportError also when it is installed but cannot reach the desktop session, e.g. over SSH
# without DISPLAY, so the error is kept for the warning.
PYNPUT_IMPORT_ERROR: ImportError | None = None
try:
    from pynput import keyboard

    HAS_PYNPUT = True
except ImportError as e:
    HAS_PYNPUT = False
    PYNPUT_IMPORT_ERROR = e

logger = logging.getLogger(__name__)


@dataclass
class KeyboardKeys:
    """The key of each teleop command, " " is the space bar."""

    sync: str = "s"
    record: str = " "
    success: str = "x"
    failure: str = "r"


class KeyboardCommands:
    """Turns key presses into `TeleopCommands`. Thread-safe."""

    def __init__(self, keys: KeyboardKeys | None = None):
        self.keys = keys or KeyboardKeys()
        self._lock = threading.Lock()
        self._commands = TeleopCommands()
        self._listener = None
        if HAS_PYNPUT:
            self._listener = keyboard.Listener(on_press=self.on_press)
            self._listener.start()
            logger.info("Keys:\n%s", self.help())
        else:
            logger.warning("pynput could not be imported, keyboard triggers disabled: %s", PYNPUT_IMPORT_ERROR)

    def help(self) -> str:
        """One line per key and what it does."""
        return "\n".join(
            f"  {'space' if key == ' ' else key}: {action}"
            for key, action in [
                (self.keys.sync, "move the robot to the operator within 3 seconds, then follow it"),
                (self.keys.record, "start recording the episode"),
                (self.keys.success, "mark the episode as successful, save it and reset"),
                (self.keys.failure, "mark the episode as failed, save it and reset"),
            ]
        )

    def on_press(self, key) -> None:
        # pynput reports the space bar as `Key.space`, which has no character
        char = " " if HAS_PYNPUT and key == keyboard.Key.space else getattr(key, "char", None)
        with self._lock:
            if char == self.keys.sync:
                self._commands.sync_position = True
            elif char == self.keys.record:
                self._commands.record = True
            elif char == self.keys.success:
                self._commands.success = True
            elif char == self.keys.failure:
                self._commands.failure = True

    def consume(self) -> TeleopCommands:
        """The commands since the last call, each reported once."""
        with self._lock:
            cmds = copy.copy(self._commands)
            self._commands = TeleopCommands()
            return cmds

    def close(self) -> None:
        if self._listener is not None:
            self._listener.stop()
