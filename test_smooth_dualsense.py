import math
import unittest
from types import SimpleNamespace
from unittest.mock import patch
from smooth_dualsense import SmoothDualSenseManager,DrivingSettings,StickFilter
from GUI_Helper_DualSense_Lib import DualSenseManager
from helmholtz_backend import LayoutController
from helmholtz_profile import HelmholtzProfile

class Mag:
    layout='helmholtz'
    calibration_active=False
    helm_profile=object()
    def __init__(self):self.calls=[];self.stops=0;self.enabled=True
    def is_connected(self):return True
    def stop(self):self.stops+=1
    def drivers_off(self):self.enabled=False
    def f1(self,*args):self.calls.append(('f1',args))
    def f2(self,*args):self.calls.append(('f2',args))
    def get_dynamic_calibration_profile(self):return None

class DrivingTests(unittest.TestCase):
    def setUp(self):
        self.mag=Mag();self.manager=SmoothDualSenseManager(self.mag)
        self.manager.ds=SimpleNamespace(state=SimpleNamespace(),connected=True)
        self.manager.amp=1;self.manager.max_freq=5
        self.manager.get_current_max_amplitude=lambda:10
    def frame(self,**values):
        self.manager.ds.state=SimpleNamespace(**values)
        self.manager.process_input(.05)
    def test_center_noise_never_changes_heading_or_elevation(self):
        m=self.manager
        for _ in range(200):m.step_steering(.09,-.06,.02,.08,.05)
        self.assertEqual(m.heading_deg,0);self.assertEqual(m.theta_deg,0)
    def test_deadzone_hysteresis_and_gentle_activation(self):
        gate=StickFilter()
        self.assertEqual(gate.apply(.14,0,.15),(0,0))
        x,_=gate.apply(.151,0,.15)
        self.assertGreater(x,0);self.assertLess(x,.01)
        gate.apply(.12,0,.15);self.assertTrue(gate.active)
        gate.apply(.09,0,.15);self.assertFalse(gate.active)
        self.assertEqual(gate.apply(.13,0,.15),(0,0))
    def test_stick_flick_is_rate_limited_and_center_holds_heading(self):
        m=self.manager;m.step_steering(1,0,0,0,.05)
        self.assertGreater(abs(m.heading_deg),0);self.assertLess(abs(m.heading_deg),4.01)
        m.step_steering(0,0,0,0,.05);heading=m.heading_deg
        for _ in range(100):m.step_steering(0,0,0,0,.05)
        self.assertEqual(m.heading_deg,heading)
    def test_unused_stick_axes_do_not_move(self):
        m=self.manager
        for _ in range(20):m.step_steering(0,1,1,0,.05)
        self.assertEqual(m.heading_deg,0);self.assertEqual(m.theta_deg,0)
    def test_both_helmholtz_layouts_allow_a_50_hz_driving_limit(self):
        for layout in ('helmholtz', 'helmholtz_x_biased'):
            with self.subTest(layout=layout):
                self.mag.layout = layout
                self.manager.max_freq = 49.95
                self.frame()
                self.frame(R1=True)
                self.assertEqual(self.manager.max_freq, 50)

    def test_elevation_leveling_is_gradual(self):
        m=self.manager;m.theta_deg=70
        self.frame(R3=True)
        self.assertGreater(m.theta_deg,65);self.assertLess(m.theta_deg,70)
        for _ in range(60):self.frame()
        self.assertAlmostEqual(m.theta_deg,0)
    def test_acceleration_takes_five_seconds(self):
        m=self.manager
        m.step_pedals(0,1,.05);self.assertAlmostEqual(m.freq,.05)
        for _ in range(99):m.step_pedals(0,1,.05)
        self.assertAlmostEqual(m.freq,5)
    def test_partial_trigger_is_gentler(self):
        for _ in range(100):self.manager.step_pedals(0,.2,.05)
        self.assertGreater(self.manager.freq,0);self.assertLess(self.manager.freq,1)
    def test_brake_requires_release_before_reverse(self):
        m=self.manager;m.freq=5
        for _ in range(35):m.step_pedals(1,0,.05)
        self.assertEqual(m.freq,0)
        for _ in range(100):m.step_pedals(1,0,.05)
        self.assertEqual(m.freq,0)
        m.step_pedals(0,0,.05);m.step_pedals(1,0,.05)
        self.assertLess(m.freq,0)
    def test_both_pedals_brake_without_reversing(self):
        m=self.manager;m.freq=3
        for _ in range(100):m.step_pedals(1,1,.05)
        self.assertEqual(m.freq,0)
    def test_coasting_is_gradual(self):
        m=self.manager;m.freq=5;m.step_pedals(0,0,.05)
        self.assertGreater(m.freq,4.8)
        for _ in range(60):m.step_pedals(0,0,.05)
        self.assertEqual(m.freq,0)
    def test_precision_reduces_acceleration_and_steering(self):
        m=self.manager;m.precision=True
        m.step_pedals(0,1,.05);self.assertAlmostEqual(m.freq,.015)
        m.freq=0;m.step_steering(1,0,0,0,.05);precise=m.heading_deg
        normal=SmoothDualSenseManager(Mag());normal.step_steering(1,0,0,0,.05)
        self.assertAlmostEqual(precise/normal.heading_deg,.3)
    def test_output_enable_ramps_field_and_disable_is_immediate(self):
        self.frame(cross=True)
        m=self.manager
        self.assertTrue(m.output_on);self.assertAlmostEqual(m.output_amp,.05)
        self.frame();self.frame(cross=True)
        self.assertFalse(m.output_on);self.assertEqual(m.output_amp,0);self.assertGreater(self.mag.stops,0)
    def test_circle_takes_priority_over_enable_and_disables_drivers(self):
        self.manager.output_on=True;self.manager.freq=2;self.manager.output_amp=1
        self.frame(circle=True,cross=True,R2_value=255)
        self.assertFalse(self.manager.output_on);self.assertEqual(self.manager.freq,0)
        self.assertFalse(self.mag.enabled);self.assertEqual(self.mag.calls,[])
        self.frame(cross=True)
        self.assertFalse(self.manager.output_on)
    def test_square_brakes_without_selecting_square_wave(self):
        m=self.manager;m.output_on=True;m.mode='sinusoid';m.freq=3
        self.frame(square=True,R2_value=255)
        self.assertLess(m.freq,3);self.assertEqual(m.mode,'sinusoid')
        for _ in range(50):self.frame(R2_value=255)
        self.assertEqual(m.freq,0)
    def test_triangle_only_changes_mode_when_stopped_and_disarms(self):
        m=self.manager;m.mode='sinusoid';m.freq=1;m.output_on=True
        self.frame(triangle=True);self.assertEqual(m.mode,'sinusoid')
        self.frame();m.freq=0
        self.frame(triangle=True);self.assertEqual(m.mode,'unidirectional');self.assertFalse(m.output_on)
    def test_static_triggers_change_strength_not_frequency(self):
        m=self.manager;m.output_on=True
        for _ in range(20):self.frame(R2_value=255)
        self.assertAlmostEqual(m.amp,2);self.assertEqual(m.freq,0)
    def test_static_brake_ignores_held_throttle_until_zero(self):
        m=self.manager;m.output_on=True;m.output_amp=1
        self.frame(square=True,R2_value=255)
        for _ in range(30):self.frame(R2_value=255)
        self.assertEqual(m.output_amp,0);self.assertEqual(m.amp,0)
    def test_controller_disconnect_stops_even_with_last_throttle_held(self):
        m=self.manager;m.connected=True;m.output_on=True;m.freq=3
        m.ds.connected=False;m.update()
        self.assertFalse(m.connected);self.assertFalse(m.output_on);self.assertEqual(m.freq,0);self.assertFalse(self.mag.enabled)
    def test_static_field_holds_when_viewing_other_tabs(self):
        m=self.manager;m.connected=True;m.output_on=True;m.output_amp=1;m.update(active=False)
        self.assertTrue(m.output_on);self.assertEqual(self.mag.stops,0)
    def test_driving_pauses_when_leaving_controller_tab(self):
        m=self.manager;m.connected=True;m.mode='sinusoid';m.output_on=True;m.freq=2;m.update(active=False)
        self.assertFalse(m.output_on);self.assertEqual(m.freq,0)
    def test_emergency_stop_works_from_other_tabs(self):
        m=self.manager;m.connected=True;m.ds.state=SimpleNamespace(circle=True)
        m.update(active=False)
        self.assertFalse(self.mag.enabled);self.assertGreater(self.mag.stops,0)
    def test_driver_disable_timeout_does_not_break_controller_polling(self):
        m=self.manager;m.output_on=True
        self.mag.drivers_off=lambda:(_ for _ in ()).throw(TimeoutError('No ACK'))
        self.frame(circle=True)
        self.assertFalse(m.output_on);self.assertIn('Enable OFF not acknowledged',m.control_message)
        self.assertNotIn('Teensy acknowledged enable OFF', m.control_message)
    def test_original_system_uses_original_input_handler(self):
        self.mag.layout='legacy'
        with patch.object(DualSenseManager,'process_input') as original:
            self.manager.process_input(.05);original.assert_called_once_with(.05)
    def test_settings_validation(self):
        with self.assertRaises(ValueError):DrivingSettings(deadzone=.5).validate()
        with self.assertRaises(ValueError):DrivingSettings(smoothing_s=math.nan).validate()
        DrivingSettings().validate()
    def test_calibration_blocks_driving_without_sending_stop(self):
        self.mag.calibration_active=True
        self.frame(cross=True,R2_value=255,LX=127)
        self.assertFalse(self.manager.output_on);self.assertEqual(self.mag.calls,[]);self.assertEqual(self.mag.stops,0)

class WaveContinuityTests(unittest.TestCase):
    def setUp(self):
        self.m=LayoutController();self.m.layout_ready=True
        self.m.helm_profile=HelmholtzProfile([2,1,-1,1,-1])
        self.fields=[];self.m._emit_field=lambda field:self.fields.append(tuple(field))
        self.m._wave_thread=SimpleNamespace(is_alive=lambda:True)
    def test_speed_update_preserves_instantaneous_phase(self):
        with patch('helmholtz_backend.time.perf_counter',return_value=0):self.m._start_rotation([0,0,1,1,1])
        self.m._emit_wave_at(.25);previous=self.fields[-1]
        with patch('helmholtz_backend.time.perf_counter',return_value=.25):self.m._start_rotation([0,0,1,1,3])
        for a,b in zip(previous,self.fields[-1]):self.assertAlmostEqual(a,b)
        self.assertAlmostEqual(self.m._wave_spec[6],math.pi/2)
    def test_steering_across_basis_boundary_does_not_flip_plane_basis(self):
        with patch('helmholtz_backend.time.perf_counter',return_value=0):self.m._start_rotation([.89,math.sqrt(1-.89**2),0,1,1])
        previous=self.m._wave_spec[1]
        with patch('helmholtz_backend.time.perf_counter',return_value=.02):self.m._start_rotation([.91,math.sqrt(1-.91**2),0,1,1])
        self.assertGreater(sum(a*b for a,b in zip(previous,self.m._wave_spec[1])),.99)

if __name__=='__main__':unittest.main(verbosity=2)
