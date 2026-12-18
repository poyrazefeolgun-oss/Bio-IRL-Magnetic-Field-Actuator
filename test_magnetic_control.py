"""Headless tests. No USB device is opened."""
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from magnetic_control import Controller


class LibraryTests(unittest.TestCase):
    def simulated(self, mode="custom"):
        lab = Controller("simulated", mode)
        d = lab._device
        d.ser = Mock(is_open=True)
        d.ser.write.side_effect = len
        d.layout_ready = True
        d._ensure_wave_thread = Mock()
        d._drivers_enabled = True
        return lab

    def test_presets(self):
        standard = Controller("test", "helmholtz")
        custom = Controller("test", "custom")
        self.assertAlmostEqual(standard.axis_limits()["x"], 5.27, places=2)
        self.assertAlmostEqual(custom.axis_limits()["x"], 10.02, places=2)
        with self.assertRaises(ValueError):
            Controller("test", "custom", wiring=["+X", "-X", "+Y", "-Y", "Z pair"])
        with self.assertRaises(ConnectionError):
            custom.enable()

    def test_helmholtz_commands(self):
        for mode in ("custom", "helmholtz"):
            lab = self.simulated(mode)
            d = lab._device
            lab.static_field((1, 0, 0), 1)
            self.assertIn(b"\nf1 ", d.ser.write.call_args.args[0])
            lab.rotate((0, 0, 1), 1, -.2)
            self.assertEqual(d._wave_spec[4], -.2)
            lab.oscillate("X", 1, 50, square=True)
            self.assertEqual(d._wave_spec[5], "axis square")
            lab.driver_current(4, -.1)
            self.assertEqual(d.ser.write.call_args.args[0], b"coil ym -0.1000\r\n")
            lab.stop()
            self.assertIsNone(d._wave_spec)

    def test_microscope(self):
        lab = self.simulated("microscope")
        d = lab._device
        lab.rotate((0, 0, 1), 1, 10)
        self.assertTrue(d.ser.write.call_args.args[0].startswith(b"f2c "))
        lab.rotate((0, 0, 1), 1, 10, square=True)
        self.assertTrue(d.ser.write.call_args.args[0].startswith(b"f3 "))
        with self.assertRaises(ValueError):
            lab.oscillate("x", 1, 1)

    def test_rejected_commands_do_not_write(self):
        lab = self.simulated("helmholtz")
        for args in [((0, 0, 0), 1, 1), ((1, 0, 0), 1, 51), ((1, 0, 0), 100, .2)]:
            with self.assertRaises(ValueError):
                lab.rotate(*args)
        with self.assertRaises(ValueError):
            lab.driver_current(2, 8.1)
        lab._device._drivers_enabled = False
        with self.assertRaises(RuntimeError):
            lab.static_field((1, 0, 0), 1)
        lab._device.ser.write.assert_not_called()

    def test_csv_and_tmag(self):
        lab = self.simulated()
        d = lab._device
        with tempfile.TemporaryDirectory() as tmp:
            first = lab.start_csv(Path(tmp) / "first.csv")
            d._handle_sample(100, 100, 200, 300)
            second = lab.start_csv(Path(tmp) / "second.csv")
            self.assertEqual(len(first.read_text().splitlines()), 2)
            with patch("magnetic_control.time.sleep", side_effect=lambda _: d._handle_sample(200, 100, 200, 300)):
                field = lab.read_field()
            self.assertEqual(field["bx_mT"], field["sensor_y_mT"])
            self.assertEqual(field["by_mT"], -field["sensor_x_mT"])
            lab.set_tmag(False)
            self.assertEqual(len(second.read_text().splitlines()), 2)
            self.assertIsNone(lab.stop_csv())
            self.assertEqual(lab.history(), [])
            with self.assertRaises(ValueError):
                lab.read_field()
            lab.set_tmag(True)
            with self.assertRaises(TimeoutError):
                lab.read_field(timeout=.002)

    def test_context_cleanup(self):
        lab = Controller("test", "microscope")
        d = lab._device
        def open_port(port):
            d.ser = Mock(is_open=True)
            d.ser.write.side_effect = len
            return True
        with patch("GUI_Helper_Teensy_Lib.MagneticControllerLib.connect", lambda self, port: open_port(port)), patch.object(d, "_send_driver_command", side_effect=lambda action, expected: expected):
            with self.assertRaisesRegex(RuntimeError, "interrupted"):
                with lab:
                    lab.enable()
                    raise RuntimeError("interrupted")
            self.assertFalse(d.layout_ready)
            self.assertEqual(d._send_driver_command.call_args.args[0], 'off')

