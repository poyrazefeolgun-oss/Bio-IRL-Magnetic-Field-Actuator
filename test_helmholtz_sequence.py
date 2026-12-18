import csv
import json
import math
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
from GUI_Helper_DualSense_Lib import VectorMath
from helmholtz_backend import LayoutController
from helmholtz_profile import HelmholtzProfile
from helmholtz_sequence import (AutomaticCalibration, linear_fit, fit_drivers,
    rotation_metrics, validation_plan)


class Clock:
    def __init__(self): self.now = 10.0
    def __call__(self): return self.now

class Event:
    def __init__(self, clock): self.clock=clock; self.stopped=False
    def is_set(self): return self.stopped
    def set(self): self.stopped=True
    def wait(self, seconds): self.clock.now += seconds; return self.stopped

class SimulatedHardware(LayoutController):
    slopes=[2, 1, -1.2, 1.5, -1.8]
    def __init__(self, clock):
        super().__init__()
        self.clock=clock; self.layout_ready=True
        self.model=None; self.coefficients=[0]*5
        self.last_sample=clock.now; self.commands=[]; self.on_count=0
        self.rotation_gain=1.0; self.stream=True; self.no_watchdog=False
        self.cancel_at=None; self.sequence=None
        self.enabled_bias = (0, 0, 0)
        self.response = [
            [slope if axis == intended else 0 for slope, intended in zip(self.slopes, (0, 1, 1, 2, 2))]
            for axis in range(3)
        ]
    def is_connected(self): return True
    def drivers_on(self): self._drivers_enabled=True; self.on_count+=1; return True
    def drivers_off(self): self.driver_off_generation+=1; self._drivers_enabled=False; return False
    def _send(self, command):
        for line in command.splitlines():
            self.commands.append(line)
            parts=line.split()
            if parts[0]=='cal': self.coefficients=[float(v) for v in parts[1:6]]
            elif parts[0]=='stop': self.model=None
            elif parts[0]=='coil': self.model=('coil', ('xp','xm','yp','ym','z').index(parts[1]), float(parts[2]))
            elif parts[0]=='f1':
                direction=VectorMath.normalize(tuple(float(v) for v in parts[1:4]))
                b=[v*float(parts[4]) for v in direction]
                self.model=('raw', [b[0]*self.coefficients[0], -b[0]*self.coefficients[1],
                    b[1]*self.coefficients[2], -b[1]*self.coefficients[3], b[2]*self.coefficients[4]])
            else: raise AssertionError('Unsupported original-firmware command: '+line)
    def _start_rotation(self, values, square=False):
        self.model=('pc_rotation', tuple(values[:3]), values[3], values[4], self.clock.now)
    def field(self, t):
        out=[.1, -.2, .3]
        if not self._drivers_enabled: return out
        out = [value + bias for value, bias in zip(out, self.enabled_bias)]
        if self.model is None: return out
        if self.model[0]=='coil':
            _, driver, amps=self.model
            currents = [amps if i == driver else 0 for i in range(5)]
        elif self.model[0]=='raw': currents=self.model[1]
        else:
            _, vector, amp, hz, start=self.model
            u,v=VectorMath.rotation_basis(vector)
            angle=2*math.pi*hz*(t-start)
            desired=[amp*self.rotation_gain*(a*math.cos(angle)+b*math.sin(angle)) for a,b in zip(u,v)]
            currents=self.helm_profile.currents(*desired)
        return [value + sum(gain * amps for gain, amps in zip(row, currents))
                for value, row in zip(out, self.response)]
    def get_latest_coil_field(self): return dict(t_s=self.clock.now)
    def get_coil_field_history(self):
        if self.cancel_at and self.clock.now >= self.cancel_at: self.sequence.cancelled.set()
        if not self.stream: return []
        rows=[]
        while self.last_sample+.005 <= self.clock.now:
            self.last_sample+=.005
            bx,by,bz=self.field(self.last_sample)
            rows.append(dict(t_s=self.last_sample,bx_mT=bx,by_mT=by,bz_mT=bz))
        return rows

class AnalysisTests(unittest.TestCase):
    def test_regression_removes_offset(self):
        fit=linear_fit([(i, -.7+2.5*i) for i in (-1,-.5,0,.5,1)])
        self.assertAlmostEqual(fit['slope'],2.5); self.assertAlmostEqual(fit['offset'],-.7)
        self.assertAlmostEqual(fit['r2'],1)
    def test_bad_driver_fit_rejected(self):
        rows=[]
        for driver in range(5):
            for current in (-1,-.5,0,.5,1):
                mean=[0,0,0]
                mean[(0,1,1,2,2)[driver]]=current if driver else current**3
                rows.append(dict(kind='coil',driver=driver,current=current,mean=mean))
        profile,fits=fit_drivers(rows,[1]*5,[1,-1,-1])
        self.assertIsNone(profile); self.assertFalse(fits[0]['passed'])
    def test_rotation_fit_free_phase_offset_and_reverse(self):
        for hz in (1,-1):
            samples=[(i*.005, .3+2*math.cos(2*math.pi*hz*i*.005+.6),
                      -.2+2*math.sin(2*math.pi*hz*i*.005+.6), .1) for i in range(800)]
            result=rotation_metrics(samples,(0,0,1),2,hz)
            self.assertTrue(result['passed'], result)
            self.assertLess(result['gain_error_fraction'],1e-10)
    def test_wrong_rotation_direction_fails(self):
        samples=[(i*.005, math.cos(2*math.pi*i*.005), math.sin(2*math.pi*i*.005),0) for i in range(800)]
        self.assertFalse(rotation_metrics(samples,(0,0,1),1,-1)['passed'])
    def test_plan_contains_all_planes_both_signs_and_at_least_three_cycles(self):
        stages=validation_plan(HelmholtzProfile([1]*5,[1]*5),True)
        rotations=[s for s in stages if s['kind']=='rotation']
        self.assertEqual(len(rotations),30)
        self.assertEqual(len(stages),44)
        self.assertTrue(all(s['record']*abs(s['hz']) >= 3-1e-9 for s in rotations))

class SequenceTests(unittest.TestCase):
    def run_simulation(self, directory, modify=lambda hw:None, rotations=True, sensor_axes=None, peak=1):
        clock=Clock(); hw=SimulatedHardware(clock); modify(hw)
        seq=AutomaticCalibration(hw,Path(directory)/'run',peak,[10]*5,[1,-1,-1],rotations=rotations, sensor_axes=sensor_axes)
        seq.cancelled=Event(clock); hw.sequence=seq
        with patch('helmholtz_sequence.time.monotonic',clock): seq.run()
        return hw,seq
    def test_complete_full_sequence_saves_and_applies_only_tested_range(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as directory:
            hw,seq=self.run_simulation(directory)
            self.assertEqual(seq.report['status'],'passed',seq.report.get('error'))
            self.assertEqual(len(seq.trials),106)
            self.assertFalse(hw.are_drivers_enabled()); self.assertFalse(hw.calibration_active)
            profile=HelmholtzProfile.load(Path(directory)/'run/profile.json')
            for slope, expected in zip(profile.slopes, hw.slopes): self.assertAlmostEqual(slope,expected)
            self.assertEqual(profile.limits,[1]*5)
            self.assertTrue((Path(directory)/'run/samples.csv').stat().st_size > 10000)
            self.assertTrue(all(t.get('passed',True) for t in seq.trials))
    def test_x_biased_full_calibration_fits_the_rewired_axes(self):
        def prepare(hw):
            hw.layout = 'helmholtz_x_biased'
            with patch.object(hw, 'is_connected', return_value=False):
                hw.set_custom_driver_loads(('Z pair', '-Y', '+Y', '+X', '-X'))
            hw.response = [
                [slope if axis == intended else 0 for slope, intended in zip(hw.slopes, (2, 1, 1, 0, 0))]
                for axis in range(3)
            ]

        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as directory:
            hw, seq = self.run_simulation(directory, prepare, peak=10)
            self.assertEqual(seq.report['status'], 'passed', seq.report.get('error'))
            profile = HelmholtzProfile.load(Path(directory) / 'run/profile.json')
            self.assertEqual(profile, hw.helm_profile)
            self.assertEqual(profile.layout, 'helmholtz_x_biased')
            self.assertEqual(profile.driver_loads, ('Z pair', '-Y', '+Y', '+X', '-X'))
            self.assertEqual(profile.limits, [10] * 5)
            self.assertEqual(len(seq.trials), 106)
            self.assertFalse(hw.are_drivers_enabled())

    def test_stream_stall_stops_before_driver_enable(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as directory:
            hw,seq=self.run_simulation(directory,lambda hw:setattr(hw,'stream',False),False)
            self.assertEqual(seq.report['status'],'failed')
            self.assertIn('stream stopped',seq.report['error'])
            self.assertEqual(hw.on_count,0); self.assertFalse(hw.are_drivers_enabled())

    def test_offset_and_cross_axis_correction_passes_static_validation(self):
        def prepare(hw):
            hw.enabled_bias = (-.107, -.145, .033)
            hw.response[0][1] = -.08
            hw.response[1][0] = .15
            hw.response[1][4] = -.20
            hw.response[2][2] = .05

        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as directory:
            hw, seq = self.run_simulation(directory, prepare, rotations=False)
            self.assertEqual(seq.report['status'], 'passed', seq.report.get('error'))
            profile = HelmholtzProfile.load(Path(directory) / 'run/profile.json')
            self.assertEqual(profile, hw.helm_profile)
            for actual, expected in zip(profile.enabled_bias_mT, hw.enabled_bias):
                self.assertAlmostEqual(actual, expected)
            self.assertTrue(all(t['vector_error_fraction'] < 1e-5 for t in seq.trials if t['kind'] == 'static'))
            self.assertFalse(hw.are_drivers_enabled())
    def test_cancel_stops_and_keeps_partial_report(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as directory:
            hw,seq=self.run_simulation(directory,lambda hw:setattr(hw,'cancel_at',14),False)
            self.assertEqual(seq.report['status'],'cancelled')
            self.assertFalse(hw.are_drivers_enabled()); self.assertIsNone(hw.helm_profile)
            self.assertTrue((Path(directory)/'run/report.json').exists())
            self.assertFalse((Path(directory)/'run/profile.json').exists())
    def test_failed_validation_restores_previous_profile(self):
        previous=HelmholtzProfile([2,1,-1.2,1.5,-1.8],[.8]*5)
        def prepare(hw): hw.helm_profile=previous; hw.rotation_gain=.6
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as directory:
            # Use one rotating scenario to isolate the quality-check rollback.
            plan=[dict(kind='rotation',label='bad gain',axis=(0,0,1),amp=.5,hz=1,settle=.6,record=3)]
            with patch('helmholtz_sequence.validation_plan',return_value=plan):
                hw,seq=self.run_simulation(directory,prepare,sensor_axes=list('zxy'))
            self.assertEqual(seq.report['status'],'failed',seq.report)
            self.assertIs(hw.helm_profile,previous)
            self.assertEqual(hw.sensor_axes, previous.sensor_axes)
            self.assertFalse(hw.are_drivers_enabled())
            self.assertFalse((Path(directory)/'run/profile.json').exists())
            self.assertTrue((Path(directory)/'run/candidate_profile.json').exists())
    def test_sequence_saves_selected_sensor_mapping(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as directory:
            hw,seq=self.run_simulation(directory,rotations=False,sensor_axes=list('zxy'))
            self.assertEqual(seq.report['status'],'passed',seq.report.get('error'))
            self.assertEqual(hw.sensor_axes,list('zxy'))
            self.assertEqual(HelmholtzProfile.load(Path(directory)/'run/profile.json').sensor_axes,list('zxy'))
    def test_only_original_commands_used_for_entire_sequence(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as directory:
            hw,seq=self.run_simulation(directory,rotations=False)
            self.assertEqual(seq.report['status'],'passed',seq.report.get('error'))
            self.assertTrue(all(c.split()[0] in {'cal','f1','coil','stop'} for c in hw.commands))

if __name__ == '__main__': unittest.main(verbosity=2)
