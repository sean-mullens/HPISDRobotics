"""AVR Pi checks: driver and HTTP failures reach the laptop, never read as success.
Mocks only - no sockets, GPIO, servo or LED drivers. Run: python3 pi/test_pi.py
"""
import importlib.util
import io
import logging
import sys
import types
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

HERE = Path(__file__).resolve().parent


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class PiHardware(unittest.TestCase):
    def setUp(self):
        logger = logging.getLogger("pi-test")
        logger.addHandler(logging.NullHandler())
        logger.propagate = False
        self.modules = patch.dict(sys.modules, {
            "logsetup": types.SimpleNamespace(get_logger=lambda _: logger, LOG_PATH="test"),
        })
        self.modules.start()
        self.addCleanup(self.modules.stop)

    def test_missing_and_failed_drivers(self):
        mod = load("avr_hw", HERE / "hardware.py")
        hw = mod.LocalHardware.__new__(mod.LocalHardware)
        hw._ring, hw._gpio = None, {}
        with self.assertRaises(RuntimeError):
            hw.led_color("red")
        with patch.dict(sys.modules, {"gpiozero": None}):
            with self.assertRaises(RuntimeError):
                hw.gpio(21, True)
        hw._ring = Mock()
        hw._ring.show.side_effect = OSError("bus failed")
        with self.assertRaises(OSError):
            hw.led_color("red")
        with self.assertRaises(ValueError):
            hw.led_color("typo")
        hw._servo_kit, hw._servos = None, {}
        hw._make_servo = Mock(return_value=None)
        with self.assertRaises(RuntimeError):
            hw.servo(1, 90)
        hw._servo_kit = types.SimpleNamespace(servo={})
        with self.assertRaises(KeyError):
            hw.servo(1, 90)
        self.assertEqual(hw._make_servo.call_count, 1, "failed PCA9685 must not switch physical outputs")

    def test_http_handler_reports_driver_failure(self):
        hardware = Mock()
        with patch.dict(sys.modules, {"hardware": types.SimpleNamespace(LocalHardware=lambda: hardware)}):
            agent = load("avr_agent", HERE / "pi_agent.py")
        for raw, fails, expected in ((b'{"cmd":"led","color":"red"}', True, 500),
                                     (b'{"cmd":"led","color":"red"}', False, 200),
                                     (b'[]', False, 400),
                                     (b'{"cmd":"gpio","pin":21,"state":"false"}', False, 400)):
            hardware.led_color.side_effect = OSError("no driver") if fails else None
            handler = agent.Handler.__new__(agent.Handler)
            handler.path, handler.client_address = "/hw", ("mock", 0)
            handler.headers = {"Content-Length": str(len(raw))}
            handler.rfile, handler.wfile = io.BytesIO(raw), io.BytesIO()
            handler.connection = Mock()
            handler.send_response, handler.end_headers = Mock(), Mock()
            handler.do_POST()
            handler.send_response.assert_called_once_with(expected)


if __name__ == "__main__":
    unittest.main()
