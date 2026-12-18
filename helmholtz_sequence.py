"""Automatic Helmholtz sweep, fitting and scenario validation, with recorded evidence."""
import csv
import json
import math
from statistics import mean
import threading
import time
from pathlib import Path
from datetime import datetime
from GUI_Helper_DualSense_Lib import VectorMath
from helmholtz_profile import HelmholtzProfile, CHANNELS, DRIVER_CURRENT_CAP_A, get_coil_wiring, solve3


class SequenceStopped(RuntimeError):
    pass


def linear_fit(points):
    """Unweighted regression of trial means, so every commanded current counts equally."""
    n = len(points)
    if n < 5:
        raise ValueError('Not enough current levels for regression.')
    mx = sum(x for x, _ in points) / n
    my = sum(y for _, y in points) / n
    sxx = sum((x-mx)**2 for x, _ in points)
    if sxx < 1e-12:
        raise ValueError('Current sweep has no span.')
    slope = sum((x-mx)*(y-my) for x, y in points) / sxx
    offset = my-slope*mx
    residuals = [y-offset-slope*x for x, y in points]
    variance = sum((y-my)**2 for _, y in points)
    r2 = 1-sum(e*e for e in residuals)/variance if variance > 1e-12 else 0
    span = abs(slope) * max(abs(x) for x, _ in points)
    return dict(slope=slope, offset=offset, r2=r2,
                peak_residual_fraction=max(abs(e) for e in residuals)/max(span, 1e-9))


def fit_drivers(trials, limits, signs, sensor_axes=None, *, layout='helmholtz', driver_loads=None):
    wiring = get_coil_wiring(layout, driver_loads)
    fits, slopes, responses = [], [], []
    for index in range(5):
        rows = [r for r in trials if r['kind'] == 'coil' and r['driver'] == index]
        axes = [linear_fit([(r['current'], r['mean'][axis]) for r in rows]) for axis in range(3)]
        primary = ('x', 'y', 'z').index(wiring.axes[index])
        fit = dict(driver=index+1, label=wiring.labels[index], **axes[primary])
        fit['cross_axis_fraction'] = max(abs(a['slope']) for i, a in enumerate(axes) if i != primary)/max(abs(fit['slope']), 1e-9)
        fit['passed'] = (abs(fit['slope']) >= .001 and fit['r2'] >= .98
                         and fit['peak_residual_fraction'] <= .1 and fit['cross_axis_fraction'] <= .25)
        fits.append(fit)
        slopes.append(fit['slope'])
        responses.append([a['slope'] for a in axes])
    if not all(f['passed'] for f in fits):
        return None, fits
    disabled = next((r['mean'] for r in reversed(trials) if r['kind'] == 'baseline'), None)
    enabled = [r['mean'] for r in trials if r['kind'] == 'coil' and r['current'] == 0]
    if disabled is None or not enabled:
        raise ValueError('Field correction needs both disabled and enabled zero-current readings.')
    enabled_bias = [mean(column) - baseline for column, baseline in zip(zip(*enabled), disabled)]
    return HelmholtzProfile(slopes, limits, signs, sensor_axes or ['y', 'z', 'x'],
                            [list(row) for row in zip(*responses)], enabled_bias, layout=layout, driver_loads=driver_loads), fits


def rotation_metrics(samples, axis, amplitude, hz):
    # Fit at the commanded frequency with a free offset and phase on each axis.
    t0 = samples[0][0]
    basis = [(1, math.cos(2*math.pi*abs(hz)*(t-t0)), math.sin(2*math.pi*abs(hz)*(t-t0))) for t, *_ in samples]
    gram = [[sum(row[i]*row[j] for row in basis) for j in range(3)] for i in range(3)]
    coeffs = [solve3(gram, [sum(row[i]*sample[a+1] for row, sample in zip(basis, samples)) for i in range(3)]) for a in range(3)]
    p, q = tuple(c[1] for c in coeffs), tuple(c[2] for c in coeffs)
    pp, qq, pq = sum(v*v for v in p), sum(v*v for v in q), sum(a*b for a, b in zip(p, q))
    discriminant = math.sqrt(max(0, (pp-qq)**2+4*pq*pq))
    large = math.sqrt(max(0, (pp+qq+discriminant)/2))
    small = math.sqrt(max(0, (pp+qq-discriminant)/2))
    normal = VectorMath.normalize(axis)
    normal_leakage = math.hypot(VectorMath.dot_product(p, normal), VectorMath.dot_product(q, normal))/amplitude
    gain_error = max(abs(large/amplitude-1), abs(small/amplitude-1))
    eccentricity = (large-small)/max(large, 1e-9)
    handedness = VectorMath.dot_product(VectorMath.cross_product(p, q), normal)
    residual = sum((sample[a+1]-sum(c*v for c, v in zip(coeffs[a], row)))**2
                   for row, sample in zip(basis, samples) for a in range(3))
    distortion = math.sqrt(residual/len(samples))/amplitude
    direction_ok = handedness * hz > 0
    return dict(gain_error_fraction=gain_error, ellipticity=eccentricity,
                normal_leakage_fraction=normal_leakage, distortion_fraction=distortion,
                direction_ok=direction_ok, passed=(gain_error <= .15 and eccentricity <= .15
                and normal_leakage <= .15 and distortion <= .15 and direction_ok))


def validation_plan(profile, rotations=True):
    limits = profile.axis_limits()
    minimum = min(limits.values())
    stages = []
    for i, axis_name in enumerate('XYZ'):
        for fraction in (.25, .7):
            for sign in (-1, 1):
                vector = tuple(sign if j == i else 0 for j in range(3))
                stages.append(dict(kind='static', label=f'{sign:+d}{axis_name} at {fraction:.0%}',
                    axis=vector, amp=min(5.0, fraction*minimum), settle=.55, record=.65))
    for sign in (-1, 1):
        axis = (sign, sign, sign)
        diagonal_limit = profile.field_limit(VectorMath.normalize(axis))
        stages.append(dict(kind='static', label=f'{sign:+d}XYZ diagonal', axis=axis,
            amp=min(5.0, .5*minimum, .7*diagonal_limit), settle=.55, record=.65))
    if rotations:
        for axis, plane in (((1, 0, 0), 'YZ'), ((0, 1, 0), 'XZ'), ((0, 0, 1), 'XY')):
            rotation_limit = profile.field_limit(*VectorMath.rotation_basis(axis))
            for hz in (.1, .5, 1, 2, 5):
                for direction in (-1, 1):
                    stages.append(dict(kind='rotation', label=f'{plane} {direction*hz:+g} Hz',
                        axis=axis, amp=min(3.0, .5*minimum, .7*rotation_limit), hz=direction*hz,
                        settle=.6, record=max(1.2, 3/hz)))
    return stages


class AutomaticCalibration:
    """Worker owns commands; all UI updates are delivered through a queue callback."""
    def __init__(self, controller, output, peak, limits, signs, rotations=True, notify=lambda event: None, sensor_axes=None):
        self.mag = controller
        self.layout = controller.layout
        self.driver_loads = controller.driver_loads
        self.wiring = controller.coil_wiring
        self.output = Path(output)
        self.peak = float(peak)
        # Never grant a current range that the sweep did not measure.
        self.limits = [min(float(v), self.peak) for v in limits]
        HelmholtzProfile([1]*5, [float(v) for v in limits], signs, layout=self.layout, driver_loads=self.driver_loads)
        if not math.isfinite(self.peak) or not .1 <= self.peak <= DRIVER_CURRENT_CAP_A:
            raise ValueError(f'Sweep peak must be between 0.1 and {DRIVER_CURRENT_CAP_A:g} driver A.')
        self.signs = list(signs)
        self.sensor_axes = list(sensor_axes or controller.sensor_axes)
        HelmholtzProfile([1]*5, self.limits, self.signs, self.sensor_axes, layout=self.layout, driver_loads=self.driver_loads)
        self.rotations = rotations
        self.notify = notify
        self.cancelled = threading.Event()
        self.trials = []
        self.report = dict(status='running', layout=self.layout, driver_loads=self.driver_loads, peak_driver_A=self.peak, tested_limits_A=self.limits,
            sensor_signs=self.signs, sensor_axes=self.sensor_axes, rotations=rotations,
            thresholds=dict(minimum_fit_r2=.98, fit_residual=.1, cross_axis=.25,
                            static_vector_error=.1, rotation_error=.15),
            calibration_basis='Commanded driver amps; actual current is not measured.')
        self.previous_profile = controller.helm_profile
        self.previous_signs = [controller.axis_sign_x, controller.axis_sign_y, controller.axis_sign_z]
        self.previous_axes = controller.sensor_axes.copy()
        self.expected_stop = controller.stop_generation
        self.expected_off = controller.driver_off_generation
        self.candidate = None
        self.finished = False
        self.trial_index = 0
        self.raw_file = None
        self.created_output = False

    def start(self):
        self.thread = threading.Thread(target=self.run, name='HelmholtzCalibration', daemon=True)
        self.thread.start()

    def cancel(self):
        self.cancelled.set()
        with self.mag._sequence_lock:
            self.mag.stop()
            if self.mag.is_connected():
                self.mag.drivers_off()

    def _check(self):
        if self.cancelled.is_set() or not self.mag.is_connected():
            raise SequenceStopped('Stopped or disconnected.')
        if self.mag.stop_generation != self.expected_stop or self.mag.driver_off_generation != self.expected_off:
            raise SequenceStopped('Stopped by STOP or Drivers OFF.')

    def _own_generations(self):
        self.expected_stop = self.mag.stop_generation
        self.expected_off = self.mag.driver_off_generation

    def _neutral(self):
        with self.mag._sequence_lock:
            self._check()
            self.mag.stop()
            self.mag.drivers_off()
            self._own_generations()

    def _cooldown(self, seconds=.4):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline:
            self._check()
            self.cancelled.wait(.025)

    def _stage(self, spec):
        self._check()
        self.trial_index += 1
        self.notify(dict(kind='progress', text=f"Scenario {self.trial_index}: {spec['label']}"))
        self._neutral()
        latest = self.mag.get_latest_coil_field()
        last_t = float(latest['t_s'])
        sensor_start = last_t
        with self.mag._sequence_lock:
            self._check()
            if spec['kind'] != 'baseline':
                self._check()
                if spec['kind'] == 'coil':
                    self.mag.single_coil_amps(CHANNELS[spec['driver']], spec['current'])
                else:
                    self.mag.calibration_field(spec['axis'], spec['amp'], spec.get('hz'))
                self._check()
                if not self.mag.drivers_on():
                    raise RuntimeError('No driver ON acknowledgment.')
        start = time.monotonic()
        last_fresh = start
        samples = []
        while time.monotonic()-start < spec['settle']+spec['record']:
            self._check()
            if spec['kind'] != 'baseline' and not self.mag.are_drivers_enabled():
                raise SequenceStopped('Drivers became disabled during a scenario.')
            for sample in self.mag.get_coil_field_history():
                t = float(sample['t_s'])
                if t <= last_t:
                    continue
                last_t = t
                last_fresh = time.monotonic()
                fields = tuple(float(sample[a+'_mT']) for a in ('bx', 'by', 'bz'))
                if not all(math.isfinite(v) for v in fields) or max(abs(v) for v in fields) >= 47.5:
                    raise ValueError('TMAG signal is invalid or approaching saturation.')
                elapsed = t-sensor_start
                self.raw_writer.writerow([self.trial_index, spec['label'], t, elapsed, *fields])
                if spec['settle'] <= elapsed <= spec['settle']+spec['record']:
                    samples.append((t, *fields))
            if time.monotonic()-last_fresh > .5:
                raise ValueError('TMAG stream stopped or timestamps went backward. Reconnect and retry.')
            self.cancelled.wait(.025)
        self._neutral()
        if len(samples) < max(20, int(spec['record']*50)):
            raise ValueError('Insufficient fresh TMAG samples for this scenario.')
        result = dict(spec, scenario=self.trial_index, sample_count=len(samples),
                      mean=[sum(row[i+1] for row in samples)/len(samples) for i in range(3)])
        if spec['kind'] == 'static':
            axis = VectorMath.normalize(spec['axis'])
            expected = [v*spec['amp'] for v in axis]
            measured = [v-b for v, b in zip(result['mean'], self.validation_baseline)]
            error = math.sqrt(sum((a-b)**2 for a, b in zip(measured, expected)))/spec['amp']
            result.update(vector_error_fraction=error, passed=error <= .1)
        elif spec['kind'] == 'rotation':
            result.update(rotation_metrics(samples, spec['axis'], spec['amp'], spec['hz']))
        self.trials.append(result)
        self.raw_file.flush()
        self._save_report()
        self._cooldown()
        return result

    def _save_report(self):
        self.report['trials'] = self.trials
        (self.output/'report.json').write_text(json.dumps(self.report, indent=2, allow_nan=False))
        # Flat scenario summary for Excel/MATLAB, in addition to all recorded samples.
        columns = ['scenario', 'kind', 'label', 'driver', 'current', 'amp', 'hz', 'sample_count',
                   'vector_error_fraction', 'gain_error_fraction', 'ellipticity',
                   'normal_leakage_fraction', 'distortion_fraction', 'direction_ok', 'passed']
        with (self.output/'scenarios.csv').open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=columns, extrasaction='ignore')
            writer.writeheader()
            writer.writerows(self.trials)

    def run(self):
        success = False
        try:
            self.output.mkdir(parents=True, exist_ok=False)
            self.created_output = True
            self.raw_file = (self.output/'samples.csv').open('w', newline='')
            self.raw_writer = csv.writer(self.raw_file)
            self.raw_writer.writerow(['scenario', 'label', 'sensor_t_s', 'scenario_t_s', 'bx_mT', 'by_mT', 'bz_mT'])
            self.mag.calibration_active = True
            with self.mag._sequence_lock:
                self._check()
                self.mag.stop()
                self.mag.drivers_off()
                self._own_generations()
                self.mag.helm_profile = None
                self.mag.sensor_axes = self.sensor_axes.copy()
                self.mag.set_axis_signs(*self.signs)
                self.mag.stop()
                self._own_generations()
            self._stage(dict(kind='baseline', label='Initial zero-field baseline', settle=.4, record=1.0))
            for driver in range(5):
                peak = self.limits[driver]
                currents = [0]+[sign*f*peak for f in (.2, .4, .6, .8, 1) for sign in (1, -1)]+[0]
                for current in currents:
                    self._stage(dict(kind='coil', label=f'{self.wiring.labels[driver]} {current:+.3g} driver A',
                        driver=driver, current=current, settle=.55, record=.65))
            baseline = self._stage(dict(kind='baseline', label='Validation zero-field baseline', settle=.4, record=1.0))
            self.validation_baseline = baseline['mean']
            self.candidate, fits = fit_drivers(self.trials, self.limits, self.signs, self.sensor_axes, layout=self.layout, driver_loads=self.driver_loads)
            self.report['driver_fits'] = fits
            with (self.output/'driver_fits.csv').open('w', newline='') as stream:
                writer = csv.DictWriter(stream, fieldnames=list(fits[0]))
                writer.writeheader(); writer.writerows(fits)
            if self.candidate is None:
                raise ValueError('Driver regression failed quality checks. Review driver_fits.csv and sensor alignment.')
            self.report['field_correction'] = dict(response_mT_per_A=self.candidate.response_mT_per_A,
                                                   enabled_bias_mT=self.candidate.enabled_bias_mT)
            self.candidate.save(self.output/'candidate_profile.json')
            with self.mag._sequence_lock:
                self._check()
                self.mag.apply_profile(self.candidate)
                self._own_generations()
            self.notify(dict(kind='candidate', slopes=self.candidate.slopes))
            for spec in validation_plan(self.candidate, self.rotations):
                self._stage(spec)
            if not all(r.get('passed', True) for r in self.trials):
                raise ValueError('Some validation scenarios failed. The new profile was not activated; review report.json.')
            self._check()
            self.candidate.save(self.output/'profile.json')
            self.report['status'] = 'passed'
            self._save_report()
            self.raw_file.close()
            self.raw_file = None
            success = True
        except Exception as exc:
            self.report.update(status='cancelled' if isinstance(exc, SequenceStopped) else 'failed', error=str(exc))
        finally:
            cleanup_error = None
            try:
                with self.mag._sequence_lock:
                    self.mag.stop()
                    if self.mag.is_connected():
                        self.mag.drivers_off()
                    if not success:
                        if self.mag.is_connected() and self.previous_profile is not None:
                            self.mag.apply_profile(self.previous_profile)
                        else:
                            self.mag.helm_profile = self.previous_profile
                        self.mag.sensor_axes = self.previous_axes.copy()
                        self.mag.set_axis_signs(*self.previous_signs)
            except Exception as exc:
                cleanup_error = str(exc)
                self.mag.helm_profile = None
                success = False
                self.report.update(status='failed', cleanup_error=cleanup_error)
            finally:
                self.mag.calibration_active = False
                if self.raw_file:
                    try:
                        self.raw_file.close()
                    except Exception as exc:
                        self.report['close_error'] = str(exc)
                if self.created_output:
                    try:
                        self._save_report()
                    except Exception as exc:
                        success = False
                        self.report.update(status='failed', save_error=str(exc))
                self.finished = True
                self.notify(dict(kind='done', passed=success, profile=self.candidate if success else None,
                                 output=str(self.output), report=self.report))


def new_run_path(parent):
    return Path(parent)/datetime.now().strftime('helmholtz_%Y%m%d_%H%M%S_%f')
