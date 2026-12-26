"""Serial bridge contracts using an in-memory port; no device or pyserial required."""

from importlib import import_module
import sys
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock, call, patch

import pytest


class PortError(OSError):
    pass


@pytest.fixture
def serial_env(monkeypatch):
    # These are the only pyserial interfaces the bridge uses. The default
    # port list is empty; an explicit port gets an in-memory connection.
    port = Mock(spec_set=["write", "close"])
    serial = ModuleType("serial")
    serial.Serial = Mock(return_value=port)
    serial.SerialException = PortError
    tools = ModuleType("serial.tools")
    tools.list_ports = SimpleNamespace(comports=lambda: [])

    with patch.dict(sys.modules, {"serial": serial, "serial.tools": tools}):
        sys.modules.pop("serial_bridge", None)
        module = import_module("serial_bridge")

    # Skip the board reset delay without patching time.sleep process-wide.
    monkeypatch.setattr(module, "time", SimpleNamespace(sleep=lambda _: None))
    return module.SerialServoBridge, serial.Serial, port


@pytest.mark.parametrize("invalid", [float("nan"), float("inf"), float("-inf")])
@pytest.mark.parametrize("axis", [0, 1], ids=["pan", "tilt"])
def test_nonfinite_angle_is_rejected_before_write(serial_env, invalid, axis):
    bridge_type, _, port = serial_env
    bridge = bridge_type("fake")
    angles = [90, 90]
    angles[axis] = invalid

    with pytest.raises(ValueError):
        bridge.send_angles(*angles)
    port.write.assert_not_called()


def test_wire_format_skips_repeat_but_sends_a_changed_pair(serial_env):
    bridge_type, _, port = serial_env
    bridge = bridge_type("fake")

    assert bridge.send_angles(12, 34) == (12, 34)
    assert bridge.send_angles(12, 34) == (12, 34)
    port.write.assert_called_once_with(b"12,34\n")

    bridge.send_angles(12, 35)
    assert port.write.call_args_list == [call(b"12,34\n"), call(b"12,35\n")]


def test_no_board_leaves_sending_a_quiet_noop(serial_env, capsys):
    bridge_type, open_port, port = serial_env
    bridge = bridge_type()
    capsys.readouterr()  # Discovery may announce that no board was found.

    assert not bridge.connected
    assert bridge.send_angles(10, 20) == (10, 20)
    assert capsys.readouterr() == ("", "")
    open_port.assert_not_called()
    port.write.assert_not_called()


def test_disconnect_during_write_closes_once_and_stops_writing(serial_env):
    bridge_type, _, port = serial_env
    bridge = bridge_type("fake")
    port.write.side_effect = [None, PortError("disconnected")]

    bridge.send_angles(10, 20)
    assert bridge.connected
    assert bridge.send_angles(11, 20) == (11, 20)
    assert not bridge.connected
    assert bridge.send_angles(12, 20) == (12, 20)
    bridge.close()
    port.close.assert_called_once_with()
    assert port.write.call_args_list == [call(b"10,20\n"), call(b"11,20\n")]
