import math
import tempfile
import unittest
from unittest.mock import patch
from pathlib import Path
from helmholtz_profile import HelmholtzProfile
from helmholtz_backend import LayoutController
from GUI_Helper_DualSense_Lib import BasicCommandManager


class FakeController(LayoutController):
    def __init__(self):
        super().__init__()
        self.commands = []
        self.layout_ready = True
    def _send(self, command):
        self.commands.append(command)

    def _start_rotation(self, values, square=False):
        from GUI_Helper_DualSense_Lib import VectorMath
        self.last_helm_command = ('square' if square else 'sinusoid', *values)
        u,v=VectorMath.rotation_basis(values[:3])
        self._wave_spec=(0,u,v,values[3],values[4],square)
        self._emit_wave_at(0)

    def is_connected(self):
        return True
    def drivers_off(self):
        self._drivers_enabled = False
        return False


class ModelTests(unittest.TestCase):
    def setUp(self):
        self.profile = HelmholtzProfile([2, 1, -1.25, 1.5, -2])
    def test_pair_current_and_signed_field(self):
        currents = self.profile.currents(4, 6, 8)
        for actual, expected in zip(currents, [2, 3, -2.4, 8/3, -2]):
            self.assertAlmostEqual(actual, expected)
        self.assertAlmostEqual(currents[0]*2, 4)
        self.assertAlmostEqual(currents[1]*1 + currents[2]*-1.25, 6)
        self.assertAlmostEqual(currents[3]*1.5 + currents[4]*-2, 8)
    def test_x_biased_translates_fields_to_the_rewired_driver_channels(self):
        m = FakeController()
        m.layout = 'helmholtz_x_biased'
        loads = ('Z pair', '-Y', '+Y', '+X', '-X')
        with patch.object(m, 'is_connected', return_value=False):
            m.set_custom_driver_loads(loads)
        profile = HelmholtzProfile([2, -1, 1, -1, 2], layout=m.layout, driver_loads=loads)
        with self.assertRaises(ValueError):
            m.apply_profile(self.profile)
        m.apply_profile(profile)
        for axis, expected in (((1, 0, 0), [0, 0, 0, -1, 0.5]),
                               ((0, 1, 0), [0, -1, 1, 0, 0]),
                               ((0, 0, 1), [1, 0, 0, 0, 0])):
            with self.subTest(axis=axis):
                m.f1(*axis, 2)
                factors = [float(v) for v in m.commands[-1].splitlines()[0].split()[1:]]
                self.assertEqual([v * sign for v, sign in zip(factors, (1, -1, 1, -1, 1))], expected)
        m.f2(0, 0, 1, 1, 51)
        self.assertEqual(m.last_helm_command[-1], 50)
        m._ensure_wave_thread = lambda: None
        m.axis_wave('z', 1, 50, square=True)
        self.assertEqual(m.last_helm_command, ('axis square', 'z', 1, 50))
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as directory:
            path = Path(directory) / 'profile.json'
            profile.save(path)
            self.assertEqual(HelmholtzProfile.load(path), profile)

    def test_live_preview_uses_active_frequency_and_display_cap(self):
        m = LayoutController()
        m.layout = 'legacy'
        m.is_connected = lambda: True
        m._drivers_enabled = True
        m._send = lambda command: None
        with patch('helmholtz_backend.time.perf_counter', return_value=10.0):
            m.f2(0, 0, 1, 2, .2)
            label, amplitude, hz, start = m.field_preview(10, 50)
            _, _, _, quarter = m.field_preview(11.25, 50)
            _, _, _, full = m.field_preview(15, 50)
            self.assertEqual((label, amplitude, hz), ('Sinusoid', 2, .2))
            for actual, expected in zip(quarter, (-2, 0, 0)):
                self.assertAlmostEqual(actual, expected)
            for actual, expected in zip(full, start):
                self.assertAlmostEqual(actual, expected)
            m.f2(0, 0, 1, 2, -100)
        label, amplitude, hz, vector = m.field_preview(10.005, 50)
        self.assertEqual(hz, -100)
        self.assertAlmostEqual(vector[0], 2)
        m.stop()
        self.assertIsNone(m.field_preview(10.01, 50)[-1])

    def test_pause_tmag_keeps_driver_acknowledgements(self):
        m = FakeController()
        m._handle_sample(100, 1, 2, 3)
        m.set_tmag_enabled(False)
        m._handle_sample(200, 1, 2, 3)
        self.assertEqual(m.get_latest_field()['timestamp_us'], 0)
        m._rx_buffer.extend(b'ACK_DRIVERS 0\r\n')
        m._parse_rx_buffer()
        self.assertEqual(m._ack_queue.get_nowait()[:2], ('drivers', False))
        with self.assertRaises(ValueError):
            m.require_tmag()
        m.set_tmag_enabled(True)
        m._handle_sample(300, 1, 2, 3)
        self.assertEqual(m.get_latest_field()['timestamp_us'], 300)
        self.assertEqual(m.commands, [])

    def test_limits(self):
        self.assertEqual(self.profile.axis_limits(), dict(x=20, y=12, z=18))
    def test_invalid_profile(self):
        for slopes in ([0, 1, 1, 1, 1], [math.nan, 1, 1, 1, 1], [math.inf]*5):
            with self.assertRaises(ValueError):
                HelmholtzProfile(slopes)
        with self.assertRaises(ValueError):
            HelmholtzProfile([1]*5, [10, 10.01, 6, 6, 6])
    def test_roundtrip(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as directory:
            path=Path(directory)/'profile.json'
            self.profile.save(path)
            self.assertEqual(HelmholtzProfile.load(path), self.profile)
    def test_uncalibrated_block(self):
        m=FakeController()
        m.f1(1, 0, 0, 2)
        self.assertEqual(m.commands, ['stop'])
    def test_static_limits(self):
        m=FakeController(); m.helm_profile=self.profile
        m.f1(0, 1, 0, 100)
        self.assertEqual(m.last_helm_command[-1], 12)
        factors=[float(v) for v in m.commands[-1].splitlines()[0].split()[1:]]
        actual=[v*sign for v,sign in zip(factors,(1,-1,1,-1,1))]
        expected=self.profile.currents(0,12,0)
        for a,b in zip(actual,expected): self.assertAlmostEqual(a,b)
    def test_rotation_limit_and_square_demand(self):
        m=FakeController(); m.helm_profile=self.profile
        m.f2(0, 0, 1, 100, -400)
        self.assertEqual(m.last_helm_command[-1], -50)
        self.assertEqual(m.last_helm_command[-2], 12)
        m.f3(1, 1, 1, 100, 400)
        self.assertLess(m.last_helm_command[-2], 12)
    def test_original_firmware_equations_reproduce_all_five_wave_currents(self):
        from GUI_Helper_DualSense_Lib import VectorMath
        m=FakeController(); m.helm_profile=self.profile
        for axis in ((1,0,0),(0,1,0),(0,0,1),(1,2,3)):
            m.f2(*axis,3,-5)
            u,v=VectorMath.rotation_basis(axis)
            for t in (0,.017,.05,.11):
                m._emit_wave_at(t)
                lines=m.commands[-1].splitlines()
                factors=[float(x) for x in lines[0].split()[1:]]
                firmware_b=float(lines[1].split()[-1])/math.sqrt(3)
                actual=[firmware_b*c*sign for c,sign in zip(factors,(1,-1,1,-1,1))]
                phase=2*math.pi*(-5)*t
                field=[3*(a*math.cos(phase)+b*math.sin(phase)) for a,b in zip(u,v)]
                expected=self.profile.currents(*field)
                for a,b in zip(actual,expected): self.assertAlmostEqual(a,b,places=6)
                self.assertTrue(all(line.split()[0] in {'cal','f1'} for line in lines))
        m.stop(); count=len(m.commands); m._emit_wave_at(.15)
        self.assertEqual(len(m.commands),count)

    def test_all_control_limits_use_new_model(self):
        m=FakeController(); m.helm_profile=self.profile
        self.assertEqual(BasicCommandManager(m).get_calibrated_axis_limits(), self.profile.axis_limits())
    def test_legacy_passthrough(self):
        m=FakeController(); m.layout='legacy'
        m.f2(0, 0, 1, 3, 400)
        self.assertEqual(m.commands[-1], 'f2 0.000 0.000 1.000 3.000 400.000')
    def test_nonfinite(self):
        m=FakeController(); m.helm_profile=self.profile
        m.f2(1, 0, 0, 2, math.nan)
        self.assertEqual(m.commands[-1], 'stop')
    def test_diagnostic_limits(self):
        for layout in ('legacy', 'helmholtz', 'helmholtz_x_biased'):
            m = FakeController()
            m.layout = layout
            for channel in ('xp', 'xm', 'yp', 'ym', 'z'):
                with self.subTest(layout=layout, channel=channel):
                    m.single_coil_amps(channel, 10)
                    self.assertEqual(m.commands[-1], f'coil {channel} 10.0000')
                    m.single_coil_amps(channel, -10)
                    self.assertEqual(m.commands[-1], f'coil {channel} -10.0000')
                    for value in (10.01, -10.01, math.nan):
                        with self.assertRaises(ValueError):
                            m.single_coil_amps(channel, value)
    def test_profile_transaction(self):
        m=FakeController(); m.apply_profile(self.profile)
        self.assertEqual(m.commands[-1], 'stop')
        self.assertEqual(m.helm_profile, self.profile)
    def test_calibration_owns_field_commands(self):
        m=FakeController(); m.calibration_active=True
        m.f1(1, 0, 0, 2)
        self.assertEqual(m.commands, [])


if __name__ == '__main__':
    unittest.main(verbosity=2)
