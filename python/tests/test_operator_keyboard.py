import logging
from types import SimpleNamespace

import pytest
from rcs.operator import keyboard as rcs_keyboard
from rcs.operator.interface import TeleopCommands
from rcs.operator.keyboard import KeyboardCommands, KeyboardKeys


@pytest.fixture(autouse=True)
def _no_listener(monkeypatch):
    # no keyboard listener in the tests, `on_press` is called directly
    monkeypatch.setattr(rcs_keyboard, "HAS_PYNPUT", False)


def press(commands: KeyboardCommands, char) -> TeleopCommands:
    commands.on_press(SimpleNamespace(char=char))
    return commands.consume()


def test_default_keys():
    commands = KeyboardCommands()
    assert commands.consume() == TeleopCommands()
    assert press(commands, "s") == TeleopCommands(sync_position=True)
    assert press(commands, " ") == TeleopCommands(record=True)
    assert press(commands, "x") == TeleopCommands(success=True)
    assert press(commands, "r") == TeleopCommands(failure=True)
    commands.close()


def test_commands_are_edge_triggered_and_collected():
    commands = KeyboardCommands()
    commands.on_press(SimpleNamespace(char="s"))
    commands.on_press(SimpleNamespace(char=" "))
    assert commands.consume() == TeleopCommands(sync_position=True, record=True)
    assert commands.consume() == TeleopCommands()


def test_other_keys_do_nothing():
    commands = KeyboardCommands()
    for key in [SimpleNamespace(char="q"), SimpleNamespace(char=None), object()]:
        commands.on_press(key)
    assert commands.consume() == TeleopCommands()


def test_configured_keys():
    commands = KeyboardCommands(KeyboardKeys(sync="a", record="b", success="c", failure="d"))
    assert press(commands, "a") == TeleopCommands(sync_position=True)
    assert press(commands, "b") == TeleopCommands(record=True)
    assert press(commands, "c") == TeleopCommands(success=True)
    assert press(commands, "d") == TeleopCommands(failure=True)
    # the defaults are free again
    assert press(commands, "s") == TeleopCommands()


def test_help_lists_every_key():
    lines = KeyboardCommands().help().splitlines()
    assert [line.split(":")[0].strip() for line in lines] == ["s", "space", "x", "r"]


def test_pynput_key_events(monkeypatch):
    keyboard = pytest.importorskip("pynput.keyboard")
    # created without a listener, then fed pynput's key types
    commands = KeyboardCommands()
    monkeypatch.setattr(rcs_keyboard, "HAS_PYNPUT", True)
    commands.on_press(keyboard.Key.space)
    assert commands.consume() == TeleopCommands(record=True)
    commands.on_press(keyboard.KeyCode.from_char("x"))
    assert commands.consume() == TeleopCommands(success=True)
    commands.on_press(keyboard.Key.enter)
    assert commands.consume() == TeleopCommands()


def test_without_pynput_keyboard_is_disabled(monkeypatch, caplog):
    # pynput raises an ImportError when it cannot reach the desktop session, the warning carries its reason
    monkeypatch.setattr(rcs_keyboard, "PYNPUT_IMPORT_ERROR", ImportError("failed to acquire X connection"))
    with caplog.at_level(logging.WARNING, logger=rcs_keyboard.__name__):
        KeyboardCommands().close()
    assert "keyboard triggers disabled: failed to acquire X connection" in caplog.text
