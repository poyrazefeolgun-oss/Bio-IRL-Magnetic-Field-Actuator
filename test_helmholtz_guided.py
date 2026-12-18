"""Verify waveform isolation, mapping persistence and real GUI direction callbacks."""
import json
import math
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch
from helmholtz_backend import LayoutController
from helmholtz_gui import HelmholtzControlSystem
from helmholtz_guided import direction_response
from helmholtz_profile import HelmholtzProfile, LABELS


class Hardware(LayoutController):
    def __init__(self):
        super().__init__()
        self.commands = []
        self.layout_ready = True
        self.timestamp = 100
        self.stream = True
        self.current = [0]*5
        self.raw_sources = 'yzx'
        self.raw_slopes = [2, -1, 1.2, -1.5, 1.8]

    def is_connected(self): return True
    def _ensure_wave_thread(self): pass
    def _send(self, command):
        self.commands.append(command)
        if command == 'stop': self.current = [0]*5
        if command.startswith('coil '):
            _, channel, amps = command.split()
            self.current = [0]*5
            self.current[('xp', 'xm', 'yp', 'ym', 'z').index(channel)] = float(amps)
    def drivers_on(self): self._drivers_enabled = True; return True
    def drivers_off(self):
        self._wave_spec = None
        self.driver_off_generation += 1
        self._drivers_enabled = False
        return False
    def get_latest_coil_field(self):
        if self.stream: self.timestamp += 10000
        raw = [.3, -.2, .1]
        if self.are_drivers_enabled():
            for driver, axis in enumerate((0, 1, 1, 2, 2)):
                raw['xyz'.index(self.raw_sources[axis])] += self.current[driver]*self.raw_slopes[driver]
        return self.sensor_to_coil_field(dict(timestamp_us=self.timestamp, **dict(zip(('bx_mT', 'by_mT', 'bz_mT'), raw))))


class WaveAndMappingTests(unittest.TestCase):
    def test_single_axis_edges_and_original_firmware_current_equations(self):
        mag = Hardware(); mag.helm_profile = HelmholtzProfile([2, 1, -1.25, 1.5, -2])
        for axis in 'xyz':
            mag.axis_square(axis, 2, 2)
            start = mag._wave_spec[0]
            for elapsed, sign in ((0, 1), (.249, 1), (.25, -1), (.499, -1), (.5, 1), (1.25, -1)):
                mag._emit_wave_at(start+elapsed)
                factors = [float(v) for v in mag.commands[-1].splitlines()[0].split()[1:]]
                currents = [v*s for v, s in zip(factors, (1, -1, 1, -1, 1))]
                expected = mag.helm_profile.currents(*[sign*2 if a == axis else 0 for a in 'xyz'])
                for actual, target in zip(currents, expected): self.assertAlmostEqual(actual, target, places=6)
        mag.stop(); count = len(mag.commands); mag._emit_wave_at(start+2)
        self.assertEqual(len(mag.commands), count)

    def test_square_input_limits_and_calibration_exclusion(self):
        mag = Hardware(); mag.helm_profile = HelmholtzProfile([1]*5, [1]*5)
        for axis, amp, hz in [('x', 2, 1), ('x', 1, 0), ('y', 1, 50.1), ('z', math.nan, 1), ('x', 1, math.inf)]:
            with self.assertRaises(ValueError): mag.axis_square(axis, amp, hz)
        mag.calibration_active = True
        with self.assertRaises(ValueError): mag.axis_square('x', 1, 1)
        self.assertFalse(mag.commands)

    def test_axial_sine_has_zero_transverse_currents_through_each_cycle(self):
        mag = Hardware()
        mag.helm_profile = HelmholtzProfile([2, 1, -1.25, 1.5, -2])
        for index, axis in enumerate('xyz'):
            mag.axis_wave(axis, 1, 2)
            start = mag._wave_spec[0]
            for elapsed, field in ((0, 0), (.0625, math.sqrt(.5)), (.125, 1), (.25, 0), (.375, -1)):
                mag._emit_wave_at(start + elapsed)
                factors = [float(value) for value in mag.commands[-1].splitlines()[0].split()[1:]]
                currents = [value * sign for value, sign in zip(factors, (1, -1, 1, -1, 1))]
                vector = [0.0, 0.0, 0.0]
                vector[index] = field
                for actual, expected in zip(currents, mag.helm_profile.currents(*vector)):
                    self.assertAlmostEqual(actual, expected, places=6)

    def test_driver_off_clears_wave_before_reenable(self):
        mag = LayoutController()
        for waveform in ('axis sine', 'axis square'):
            with self.subTest(waveform=waveform):
                mag._wave_spec = (0, (1, 0, 0), (0, 0, 0), 1, 1, waveform, 0)
                with patch.object(mag, '_send') as send, patch.object(type(mag).__mro__[1], 'drivers_off', return_value=False):
                    mag.drivers_off()
                    send.assert_called_once_with('stop')
                self.assertIsNone(mag._wave_spec)

    def test_mapping_applies_to_live_history_and_legacy_remains_default(self):
        mag = Hardware(); mag.apply_profile(HelmholtzProfile([1]*5, sensor_axes=['z', 'x', 'y']))
        raw = dict(bx_mT=1, by_mT=2, bz_mT=3)
        mag._history.append(raw)
        mapped = mag.get_coil_field_history()[0]
        self.assertEqual([mapped[f'b{a}_mT'] for a in 'xyz'], [3, -1, -2])
        self.assertEqual([mapped[f'sensor_{a}_mT'] for a in 'xyz'], [1, 2, 3])
        mag.layout = 'legacy'
        self.assertEqual([mag.sensor_to_coil_field(raw)[f'b{a}_mT'] for a in 'xyz'], [2, -3, -1])

    def test_new_and_old_profile_files(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as folder:
            path = Path(folder)/'profile.json'
            profile = HelmholtzProfile([1]*5, sensor_axes=['x', 'z', 'y'])
            profile.save(path); self.assertEqual(HelmholtzProfile.load(path), profile)
            data = json.loads(path.read_text()); del data['sensor_axes']; data['version'] = 1; path.write_text(json.dumps(data))
            self.assertEqual(HelmholtzProfile.load(path).sensor_axes, ['y', 'z', 'x'])
        with self.assertRaises(ValueError): HelmholtzProfile([1]*5, sensor_axes=['x', 'x', 'z'])

    def test_ambiguous_weak_and_nonreversing_responses_are_rejected(self):
        for means in [((0, 0, 0), (.001, 0, 0), (-.001, 0, 0)),
                      ((0, 0, 0), (1, .5, 0), (-1, -.5, 0)),
                      ((0, 0, 0), (1, 0, 0), (.5, 0, 0))]:
            self.assertFalse(direction_response(means, 'x', 1, 'xyz', [1]*3)['clear'])


class GuidedGuiTests(unittest.TestCase):
    def setUp(self):
        self.app = HelmholtzControlSystem(); self.app.withdraw()
        self.mag = Hardware(); self.app.mag = self.mag
        for manager in (self.app.hardware, self.app.basic_control, self.app.keyboard_control, self.app.dualsense):
            manager.mag = self.mag

    def tearDown(self):
        for task in self.app.tk.call('after', 'info'): self.app.tk.call('after', 'cancel', task)
        self.app.destroy()

    def phase(self):
        for _ in range(10):
            self.app.capture['start'] = time.monotonic()-.8
            self.app.direction_tick(self.app.capture_generation)
        self.app.capture['start'] = time.monotonic()-1.5
        self.app.direction_tick(self.app.capture_generation)

    def finish_direction(self, index):
        self.app.direction_target.set(LABELS[index]); self.app.direction_target_changed()
        self.app.start_direction_check()
        for stage in range(3):
            if stage: self.app.direction_phase(self.app.capture_generation)
            self.phase()

    def test_x_pair_and_both_independent_z_drivers(self):
        self.app.open_coil_diagnostics()
        self.assertEqual(self.app.tabview.get(), 'Calibration')
        self.assertIn('MD5 -Z: awaiting test', self.app.direction_history.cget('text'))
        # The simulated sensor uses YZX, unlike the measured YXZ preset.
        for choice, axis in zip(self.app.sensor_axis_choices, 'YZX'):
            choice.set(axis)
        for index in (0, 3, 4):
            self.finish_direction(index)
            self.assertIsNone(self.app.capture)
            self.assertFalse(self.mag.are_drivers_enabled())
            self.assertEqual(self.mag.current, [0]*5)
            result = self.app.direction_results[LABELS[index]]
            self.assertTrue(result['clear'])
            self.assertEqual(result['source'], 'y' if index == 0 else 'x')
        self.assertIn('Polarity is opposite', self.app.direction_status.cget('text'))
        history = self.app.direction_history.cget('text')
        self.assertIn('MD1 X pair (parallel) at 0.5 A/coil estimated (1 A MD1 total): raw +Y, mapped +X', history)
        self.assertIn('MD4 +Z at 0.5 driver A: raw −X, mapped +Z', history)
        self.assertIn('MD5 -Z at 0.5 driver A: raw +X, mapped −Z', history)
        self.assertIn('MD2 +Y: awaiting test', history)

    def test_direction_check_doubles_current_only_for_parallel_x_coils(self):
        self.app.set_entry(self.app.direction_amps, '5')
        for index in range(5):
            with self.subTest(driver=LABELS[index]):
                before = len(self.mag.commands)
                self.finish_direction(index)
                pulses = [command.split() for command in self.mag.commands[before:] if command.startswith('coil ')]
                amps = 10 if index == 0 else 5
                self.assertEqual([float(parts[2]) for parts in pulses], [amps, -amps])
                unit = 'A per X coil' if index == 0 else 'Driver A'
                self.assertEqual(self.app.direction_current_unit.cget('text'), unit)
                self.assertTrue(self.app.direction_results[LABELS[index]]['clear'])
                self.assertEqual(self.mag.current, [0]*5)
                self.assertFalse(self.mag.are_drivers_enabled())

    def test_direction_check_rejects_above_five_and_nonfinite_current(self):
        for amps in ('5.01', 'nan', 'inf'):
            with self.subTest(amps=amps):
                before = len(self.mag.commands)
                self.app.set_entry(self.app.direction_amps, amps)
                self.app.start_direction_check()
                self.assertIsNone(self.app.capture)
                self.assertEqual(len(self.mag.commands), before)
                self.assertIn('0.05-5', self.app.direction_status.cget('text'))

    def test_doubled_x_current_respects_configured_and_profile_limits(self):
        self.app.set_entry(self.app.direction_amps, '2.5')
        self.app.set_entry(self.app.limit_entries[0], '4')
        self.app.start_direction_check()
        self.assertIsNone(self.app.capture)
        self.assertIn('5 A total, above its 4 A driver limit', self.app.direction_status.cget('text'))
        self.app.set_entry(self.app.limit_entries[0], '10')
        self.mag.helm_profile = HelmholtzProfile([1]*5, [1]*5)
        self.app.start_direction_check()
        self.assertIsNone(self.app.capture)
        self.assertIn('Enter at most 0.5 A per X coil', self.app.direction_status.cget('text'))

    def test_axis_mapping_detects_permutation_without_guessing_signs(self):
        self.mag.raw_sources = 'zxy'
        for index in (0, 1, 3): self.finish_direction(index)
        self.app.use_detected_sensor_axes()
        self.assertEqual(self.app.selected_sensor_axes(), list('zxy'))
        self.assertEqual([e.get() for e in self.app.sign_choices], ['1', '-1', '-1'])
        self.assertIsNone(self.mag.helm_profile)
        self.assertEqual(self.mag.sensor_axes, list('zxy'))

    def test_stale_stream_stops_and_does_not_record_result(self):
        self.mag.stream = False
        self.app.start_direction_check(); self.phase()
        self.assertIsNone(self.app.capture)
        self.assertFalse(self.app.direction_results)
        self.assertFalse(self.mag.are_drivers_enabled())
        self.assertIn('fresh raw', self.app.direction_status.cget('text'))

    def test_stop_and_driver_off_cannot_restart_between_phases(self):
        for stop in (self.mag.stop, self.mag.drivers_off):
            self.app.start_direction_check(); self.phase()
            stop(); self.app.direction_phase(self.app.capture_generation)
            self.assertIsNone(self.app.capture)
            self.assertEqual(self.mag.current, [0]*5)
            self.assertFalse(self.mag.are_drivers_enabled())

    def test_uncalibrated_pair_block_and_limit_validation(self):
        self.app.direction_target.set('Z pair (calibrated)')
        self.app.direction_target_changed(); self.app.start_direction_check()
        self.assertIsNone(self.app.capture)
        self.assertIn('applied profile', self.app.direction_status.cget('text'))
        self.app.direction_target.set(LABELS[0]); self.app.set_entry(self.app.limit_entries[0], '.1')
        self.app.start_direction_check()
        self.assertIsNone(self.app.capture)
        self.assertIn('Enter at most 0.05 A per X coil', self.app.direction_status.cget('text'))

    def test_axial_wave_gui_uses_selected_axis_and_static_default_calibration(self):
        self.mag.helm_profile = HelmholtzProfile([2, 1, -1, 1.5, -1.5])
        self.mag.drivers_on()
        self.app.set_entry(self.app.entry_amp, '1.2'); self.app.set_entry(self.app.entry_hz, '.5')
        for mode, axis in (('Axis square', 'Z'), ('Axis sine', 'Y')):
            self.app.wave_mode.set(mode)
            self.app.field_axis.set(axis)
            self.app.on_basic_mode_change()
            self.app.send_basic_command()
            self.assertEqual(self.mag.last_helm_command, (mode.lower(), axis.lower(), 1.2, .5))
        self.assertTrue(self.app.sequence_suite.get().startswith('Static'))
        self.assertEqual(self.app.entry_v1.winfo_manager(), '')
        self.app.stop_all_output(); self.assertIsNone(self.mag._wave_spec)

    def test_load_applies_saved_mapping_and_leaves_drivers_off(self):
        profile = HelmholtzProfile([1]*5, sensor_axes=list('zxy'),
            response_mT_per_A=[[1, -.05, 0, 0, 0], [.1, 1, 1, 0, 0], [0, 0, 0, 1, 1]],
            enabled_bias_mT=[.1, -.1, .03])
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as folder:
            path = Path(folder)/'profile.json'; profile.save(path)
            with patch('helmholtz_gui.filedialog.askopenfilename', return_value=str(path)):
                self.app.load_profile()
        self.assertEqual(self.mag.helm_profile, profile)
        self.assertEqual(self.app.read_profile(), profile)
        self.assertEqual(self.app.selected_sensor_axes(), list('zxy'))
        self.assertFalse(self.mag.are_drivers_enabled())


if __name__ == '__main__': unittest.main(verbosity=2)
