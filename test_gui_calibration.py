"""Exercise the actual Tk calibration callbacks with simulated TMAG telemetry."""
import time
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
from helmholtz_gui import HelmholtzControlSystem
from helmholtz_backend import LayoutController
from helmholtz_profile import HelmholtzProfile, PREVIOUS_CUSTOM_LOADS

class SimulatedController(LayoutController):
    def __init__(self):
        super().__init__()
        self.layout_ready = True
        self.amps = 0
        self.timestamp = 0
    def is_connected(self): return True
    def _send(self, command):
        if command.startswith('coil '): self.amps = float(command.split()[-1])
        if command == 'stop': self.amps = 0
    def drivers_on(self):
        self._drivers_enabled=True
        return True
    def drivers_off(self):
        self.driver_off_generation += 1
        self._drivers_enabled=False
        return False
    def get_latest_coil_field(self):
        self.timestamp += 10000
        return dict(timestamp_us=self.timestamp, bx_mT=0.2+2*self.amps, by_mT=-0.3, bz_mT=0.1)

class GuiCalibrationTests(unittest.TestCase):
    def setUp(self):
        self.app = HelmholtzControlSystem()
        self.app.withdraw()
        self.fake = SimulatedController()
        self.app.mag=self.fake
        for manager in (self.app.hardware, self.app.basic_control, self.app.keyboard_control, self.app.dualsense):
            manager.mag=self.fake
    def tearDown(self):
        for task in self.app.tk.call('after', 'info'):
            self.app.tk.call('after', 'cancel', task)
        self.app.destroy()
    def sample_phase(self):
        for _ in range(10):
            self.app.capture['start']=time.monotonic()-.8
            self.app.capture_tick(self.app.capture_generation)
        self.app.capture['start']=time.monotonic()-1.5
        self.app.capture_tick(self.app.capture_generation)
    def test_signed_pulse_measurement_and_shutdown(self):
        self.app.start_capture(0)
        self.assertIsNotNone(self.app.capture)
        self.sample_phase()
        self.assertEqual(self.app.capture['stage'], 1)
        self.app.capture_phase(self.app.capture_generation)
        self.sample_phase()
        self.assertIsNone(self.app.capture)
        self.assertAlmostEqual(float(self.app.slope_entries[0].get()), 2)
        self.assertFalse(self.fake.are_drivers_enabled())
        self.assertEqual(self.fake.amps, 0)
    def test_stop_between_pulses(self):
        self.app.start_capture(0); self.sample_phase()
        self.fake.stop()
        self.app.capture_phase(self.app.capture_generation)
        self.assertIsNone(self.app.capture)
        self.assertEqual(self.fake.amps, 0)
    def test_disable_between_pulses(self):
        self.app.start_capture(0); self.sample_phase()
        self.fake.drivers_off()
        self.app.capture_phase(self.app.capture_generation)
        self.assertIsNone(self.app.capture)
        self.assertEqual(self.fake.amps, 0)
    def test_original_layout_restores_profile(self):
        self.app.mag = LayoutController()
        self.app.select_layout('Microscope Mount')
        self.assertEqual(self.app.mag.layout, 'legacy')
        self.assertIsNotNone(self.app.mag.get_dynamic_calibration_profile())

class GlobalModeTests(unittest.TestCase):
    def setUp(self):
        with patch.object(HelmholtzControlSystem, 'custom_wiring_path', side_effect=FileNotFoundError):
            self.app = HelmholtzControlSystem()
        self.app.withdraw()
    def tearDown(self):
        for task in self.app.tk.call('after', 'info'):
            self.app.tk.call('after', 'cancel', task)
        self.app.destroy()
    def test_same_five_tabs_and_mode_specific_calibration(self):
        app=self.app
        expected=['Basic', 'Calibration', 'Keyboard', 'DualSense', 'Magnetic Field Measurements']
        self.assertEqual(sorted(app.tabview._name_list, key=app.tabview.index), expected)
        app.update_idletasks()
        self.assertEqual(app.helm_calibration_frame._parent_frame.winfo_manager(), 'grid')
        self.assertEqual(app.cal_frame.winfo_manager(), '')
        app.select_layout('Microscope Mount')
        self.assertEqual(sorted(app.tabview._name_list, key=app.tabview.index), expected)
        self.assertEqual(app.helm_calibration_frame._parent_frame.winfo_manager(), '')
        self.assertEqual(app.cal_frame.winfo_manager(), 'grid')
        self.assertTrue(all(w.winfo_manager() == 'grid' for w in app.legacy_calibration_widgets))
    def test_independent_controls_and_profile_roundtrip(self):

        from GUI_Helper_DualSense_Lib import DUALSENSE_SETTINGS
        app=self.app
        profile=HelmholtzProfile([2, 1, -1, 1, -1])
        app.mag.apply_profile(profile)
        app.set_entry(app.entry_hz, '0.7')
        app.set_entry(app.entry_kb_hz, '0.4')
        app.wave_mode.set('Unidirectional')
        app.select_layout('Microscope Mount')
        self.assertEqual(DUALSENSE_SETTINGS['max_max_freq_hz'], 500)
        self.assertEqual(app.entry_kb_hz.get(), '10.0')
        self.assertIsNotNone(app.mag.get_dynamic_calibration_profile())
        app.set_entry(app.entry_hz, '300')
        app.wave_mode.set('Sinusoid')
        app.select_layout('Helmholtz (0-50 Hz)')
        self.assertEqual(app.entry_hz.get(), '0.7')
        self.assertEqual(app.entry_kb_hz.get(), '0.4')
        self.assertEqual(app.wave_mode.get(), 'Unidirectional')
        self.assertIs(app.mag.helm_profile, profile)
        self.assertIsNone(app.mag.get_dynamic_calibration_profile())
        self.assertEqual(DUALSENSE_SETTINGS['max_max_freq_hz'], 50)
        self.assertFalse(app.dualsense.output_on)
        app.select_layout('Microscope Mount')
        self.assertEqual(app.entry_hz.get(), '300')
        self.assertEqual(app.wave_mode.get(), 'Sinusoid')
    def assign_custom_loads(self, loads):
        app = self.app
        with TemporaryDirectory(dir=Path(__file__).parent) as directory:
            path = Path(directory) / 'wiring.json'
            for choice, load in zip(app.driver_load_choices, loads):
                choice.set(load)
            with patch.object(app, 'custom_wiring_path', return_value=path):
                app.apply_custom_wiring()
            self.assertEqual(app.mag.driver_loads, tuple(loads))
            self.assertTrue(path.is_file())

    def test_x_biased_keeps_its_profile_and_controls_separate(self):
        app = self.app
        standard = HelmholtzProfile([1] * 5)
        app.apply_entries(standard)
        app.select_layout('Helmholtz Custom (0-50 Hz)')
        self.assertEqual(app.mag.driver_loads, ('Z pair', '+Y', '-Y', '+X', '-X'))
        self.assertEqual(app.read_profile(), app.mag.helm_profile)
        self.assertEqual(app.mag.helm_profile.limits, [10] * 5)
        self.assign_custom_loads(PREVIOUS_CUSTOM_LOADS)
        self.assertEqual(app.direction_target.get(), 'MD1 +X')
        self.assertEqual(app.direction_current_unit.cget('text'), 'Driver A')
        self.assertIn('MD5 Z pair', app.direction_target.cget('values'))
        self.assertIn('X pair (calibrated)', app.direction_target.cget('values'))
        app.apply_entries(standard)
        self.assertIsNone(app.mag.helm_profile)
        biased = HelmholtzProfile([2] * 5, layout='helmholtz_x_biased')
        app.apply_entries(biased)
        self.assertIs(app.mag.helm_profile, biased)
        app.set_entry(app.entry_kb_hz, '50')
        self.assertTrue(app.commit_keyboard_values())
        app.select_layout('Helmholtz (0-50 Hz)')
        self.assertIs(app.mag.helm_profile, standard)
        app.select_layout('Helmholtz Custom (0-50 Hz)')
        self.assertIs(app.mag.helm_profile, biased)
        self.assertEqual(float(app.entry_kb_hz.get()), 50)
        self.assertFalse(app.dualsense.output_on)
        self.assign_custom_loads(('Z pair', '-Y', '+Y', '+X', '-X'))
        self.assertIsNone(app.mag.helm_profile)
        self.assertEqual(app.direction_target.get(), 'MD1 Z pair')
        app.apply_entries(biased)
        self.assertIsNone(app.mag.helm_profile)
        self.assertIn('Profile wiring differs', app.coil_status.cget('text'))

    def test_manual_limits_accept_10_amps_in_both_helmholtz_modes(self):
        app = self.app
        for mode in ('Helmholtz (0-50 Hz)', 'Helmholtz Custom (0-50 Hz)'):
            with self.subTest(mode=mode):
                app.select_layout(mode)
                if app.mag.layout == 'helmholtz_x_biased':
                    self.assign_custom_loads(PREVIOUS_CUSTOM_LOADS)
                self.assertEqual(app.limit_entries[-1].get(), '6.0' if app.mag.driver_loads else '8.0')
                for slope, limit in zip(app.slope_entries, app.limit_entries):
                    app.set_entry(slope, '1')
                    app.set_entry(limit, '10')
                app.apply_entries()
                self.assertEqual(app.mag.helm_profile.limits, [10] * 5)
                app.set_entry(app.limit_entries[-1], '10.01')
                app.apply_entries()
                self.assertIn('at most 10 A', app.coil_status.cget('text'))
                self.assertEqual(app.mag.helm_profile.limits, [10] * 5)

    def test_connected_switch_rejected_without_changing_mode(self):
        app=self.app
        app.mag.is_connected=lambda: True
        app.select_layout('Microscope Mount')
        self.assertEqual(app.mag.layout, 'helmholtz')
        self.assertEqual(app.active_mode, 'helmholtz')
        self.assertEqual(app.layout_choice.get(), 'Helmholtz (0-50 Hz)')
    def test_helmholtz_keyboard_fine_steps_and_limit(self):
        app=self.app
        app.set_entry(app.entry_kb_hz, '0.25')
        app.apply_keyboard_adjustment('o', initial_press=True)
        self.assertEqual(app.entry_kb_hz.get(), '0.35')
        app.set_entry(app.entry_kb_hz, '49.99')
        app.apply_keyboard_adjustment('o', initial_press=True)
        self.assertEqual(app.entry_kb_hz.get(), '50.00')
        app.set_entry(app.entry_kb_hz, '0.01')
        app.apply_keyboard_adjustment('p', initial_press=True)
        self.assertEqual(app.entry_kb_hz.get(), '0.00')

    def test_driving_settings_validate_and_remain_helmholtz_only(self):
        app=self.app
        app.set_entry(app.driving_entries['deadzone'][0],'20')
        app.apply_driving_settings()
        self.assertEqual(app.dualsense.driving_settings.deadzone,.2)
        app.select_layout('Microscope Mount')
        self.assertEqual(app.driving_settings_card.winfo_manager(),'')
        app.select_layout('Helmholtz (0-50 Hz)')
        self.assertEqual(app.driving_settings_card.winfo_manager(),'grid')
        self.assertEqual(app.dualsense.driving_settings.deadzone,.2)
    def test_driving_settings_cannot_change_during_output(self):
        app=self.app;original=app.dualsense.driving_settings
        app.dualsense.output_on=True
        app.set_entry(app.driving_entries['deadzone'][0],'25')
        app.apply_driving_settings()
        self.assertIs(app.dualsense.driving_settings,original)
        self.assertIn('OFF',app.dualsense.control_message)
        app.dualsense.output_on=False

    def test_record_switch_starts_and_stops_csv_and_recovers_from_cancel(self):
        app = self.app
        self.assertEqual(app.record_switch.get(), 0)
        self.assertFalse(app.mag.is_logging())
        app.mag.is_connected = lambda: True
        app.sync_tmag()
        app.record_switch.select()
        with patch('GUI_Test3.filedialog.asksaveasfilename', return_value=''):
            app.toggle_field_log()
        self.assertEqual(app.record_switch.get(), 0)
        with TemporaryDirectory(dir=Path(__file__).parent) as directory:
            path = str(Path(directory) / 'field.csv')
            app.record_switch.select()
            with patch('GUI_Test3.filedialog.asksaveasfilename', return_value=path):
                app.toggle_field_log()
            self.assertTrue(app.mag.is_logging())
            app.record_switch.deselect()
            app.toggle_field_log()
            self.assertFalse(app.mag.is_logging())
            self.assertTrue(Path(path).is_file())

    def test_driver_error_has_large_status_and_detail(self):
        app = self.app
        app.motor_drivers_on()
        self.assertEqual(app.lbl_driver_status.cget('text'), 'ERROR')
        self.assertIn('Not connected', app.lbl_driver_error.cget('text'))

    def test_controller_driver_state_is_reflected_in_sidebar(self):
        app=self.app
        self.assertEqual(app.lbl_driver_status.cget('text'), 'DISCONNECTED')
        app.mag.is_connected = lambda: True
        app.mag.drivers_on = lambda: True
        app.motor_drivers_on()
        self.assertEqual(app.lbl_driver_status.cget('text'), 'ON')
        app.drivers_enabled=True;app.mag._drivers_enabled=False
        app.poll_dual_sense()
        self.assertFalse(app.drivers_enabled)
        self.assertEqual(app.lbl_driver_status.cget('text'), 'OFF')

if __name__ == '__main__': unittest.main(verbosity=2)
