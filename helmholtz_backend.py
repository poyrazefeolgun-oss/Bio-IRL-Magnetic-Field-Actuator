"""Additional layout support; the original serial/telemetry backend is retained."""
import math
import threading
import time
from GUI_Helper_Teensy_Lib import MagneticControllerLib
from GUI_Helper_DualSense_Lib import VectorMath
from helmholtz_profile import (CHANNELS, COIL_LAYOUTS, CUSTOM_LAYOUT, DRIVER_CURRENT_CAP_A,
                               HELMHOLTZ_MAX_HZ, MODE_LABELS, UNASSIGNED_WIRING,
                               get_coil_wiring, validate_driver_loads)


class LayoutController(MagneticControllerLib):
    def __init__(self):
        super().__init__()
        self.tmag_enabled = True
        self._sample_lock = threading.Lock()
        self._sequence_lock = threading.RLock()
        self._wave_spec = None
        self._display_spec = None
        self.driver_error = None
        self._wave_thread = None
        self._wave_quit = threading.Event()
        self.last_helm_command = None
        self.calibration_active = False
        self.stop_generation = 0
        self.driver_off_generation = 0
        self.layout = 'helmholtz'
        self._custom_loads = None
        self.sensor_axes = ['y', 'z', 'x']
        self.helm_profile = None
        self.layout_ready = False
        self.last_notice = 'Helmholtz: connect, measure slopes, then apply a profile.'

    @property
    def driver_loads(self):
        return self._custom_loads if self.layout == CUSTOM_LAYOUT else None

    @property
    def coil_wiring(self):
        if self.layout == CUSTOM_LAYOUT and self.driver_loads is None:
            return UNASSIGNED_WIRING
        return get_coil_wiring(self.layout, self.driver_loads)

    def set_custom_driver_loads(self, loads):
        loads = validate_driver_loads(loads)
        with self._sequence_lock:
            if self.is_connected() or self.calibration_active:
                raise ValueError('Disconnect the Teensy before changing the driver mapping.')
            if loads != self._custom_loads:
                self._custom_loads = loads
                if self.layout == CUSTOM_LAYOUT:
                    self.helm_profile = None

    def check_profile_wiring(self, profile):
        if self.layout != profile.layout:
            raise ValueError(f'This profile belongs to {MODE_LABELS[profile.layout]}. Select that mode to apply it.')
        if self.driver_loads != profile.driver_loads:
            expected = ', '.join(f'MD{i} {load}' for i, load in enumerate(profile.driver_loads, 1))
            raise ValueError(f'Profile wiring differs. Set this mapping first: {expected}.')

    def connect(self, port):
        self.layout_ready = False
        if self.layout == CUSTOM_LAYOUT and self.driver_loads is None:
            self.last_notice = 'Set driver assignments in Calibration before connecting in Helmholtz Custom.'
            self.connection_error = self.last_notice
            return False
        if not super().connect(port):
            return False
        try:
            self.stop()
            self._acknowledge_enable_off()
            self.layout_ready = True
            if self.layout in COIL_LAYOUTS and self.helm_profile:
                self.apply_profile(self.helm_profile)
            return True
        except Exception as exc:
            self.last_notice = str(exc)
            self.connection_error = f'Teensy initialization failed: {exc}'
            self.disconnect()
            return False

    def _handle_sample(self, timestamp_us, raw_x, raw_y, raw_z):
        # Keep parsing serial traffic so driver acknowledgements still arrive.
        with self._sample_lock:
            if self.tmag_enabled:
                super()._handle_sample(timestamp_us, raw_x, raw_y, raw_z)

    def set_tmag_enabled(self, enabled):
        with self._sample_lock:
            if self.calibration_active or self.tmag_enabled == enabled:
                return
            self.tmag_enabled = enabled
            if not enabled:
                self.stop_csv_log()
                self._history.clear()
                with self._field_lock:
                    self._latest_field = dict.fromkeys(self._latest_field, 0)
            self._first_timestamp_us = None
            self._sample_count_window = 0
            self._sample_rate_hz = 0
            self._last_rate_time = time.perf_counter()

    def require_tmag(self):
        if not self.tmag_enabled:
            raise ValueError('Resume live TMAG readings before calibration.')

    def _acknowledge_enable_off(self):
        self.drivers_off()

    def drivers_on(self):
        try:
            enabled = super().drivers_on()
        except Exception as exc:
            self.driver_error = f'Enable ON failed: {exc}'
            raise
        self.driver_error = None
        return enabled

    def drivers_off(self):
        with self._sequence_lock:
            wave = self._wave_spec
            self._wave_spec = None
            self.driver_off_generation += 1
            if wave is not None and wave[5] in ('axis sine', 'axis square'):
                self._send('stop')
            try:
                enabled = super().drivers_off()
            except Exception as exc:
                self.driver_error = f'Enable OFF failed: {exc}'
                raise
            self.driver_error = None
            return enabled

    def stop(self):
        with self._sequence_lock:
            self._wave_spec = None
            self._display_spec = None
            self.stop_generation += 1
            super().stop()

    def disconnect(self):
        self.layout_ready = False
        self._wave_quit.set()
        super().disconnect()
        self._display_spec = None
        self.driver_error = None
        if self._wave_thread and self._wave_thread is not threading.current_thread():
            self._wave_thread.join(timeout=1.0)

    def apply_profile(self, profile):
        # Helmholtz calibration lives on the PC; retain the original serial protocol.
        self.check_profile_wiring(profile)
        if self.is_connected():
            if not self.layout_ready:
                raise ValueError('Select Helmholtz while disconnected first.')
            self.stop()
            self.drivers_off()

        self.helm_profile = profile
        self.sensor_axes = profile.sensor_axes.copy()
        self.set_axis_signs(*profile.sensor_signs)
        self.clear_dynamic_calibration_profile()
        self.last_notice = f'Helmholtz profile applied; drivers OFF. Maximum rotation {HELMHOLTZ_MAX_HZ:g} Hz.'

    def calibration_field(self, axis, amplitude, hz=None):
        # Called synchronously while the sequence holds _sequence_lock. Other
        # GUI commands remain blocked by calibration_active between calls.
        if not self.calibration_active:
            raise RuntimeError('No automatic calibration owns field control.')
        self.calibration_active = False
        try:
            if hz is None:
                self.f1(*axis, amplitude)
            else:
                self.f2(*axis, amplitude, hz)
        finally:
            self.calibration_active = True

    def set_calibration(self, *args, **kwargs):
        if self.layout in COIL_LAYOUTS:
            return  # The original Basic calibration entries belong to the legacy layout.
        return super().set_calibration(*args, **kwargs)

    def load_dynamic_calibration_profile(self, path):
        if self.layout in COIL_LAYOUTS:
            raise ValueError('Legacy dynamic profiles belong to the original coils. Use Helmholtz Calibration.')
        return super().load_dynamic_calibration_profile(path)

    def get_helm_axis_limits(self):
        if self.layout in COIL_LAYOUTS:
            return self.helm_profile.axis_limits() if self.helm_profile else dict(x=0, y=0, z=0)
        return None

    def get_helm_field_limit(self, axis, *, rotating=False, square=False):
        if self.layout not in COIL_LAYOUTS:
            return None
        if not self.helm_profile:
            return 0.0
        if rotating:
            return self.helm_profile.field_limit(*VectorMath.rotation_basis(axis), square=square)
        return self.helm_profile.field_limit(axis)

    def sensor_to_coil_field(self, field):
        mapped = super().sensor_to_coil_field(field)
        if self.layout in COIL_LAYOUTS:
            for axis, source in zip('xyz', self.sensor_axes):
                mapped[f'b{axis}_mT'] = getattr(self, f'axis_sign_{axis}') * float(field.get(f'b{source}_mT', 0))
        return mapped

    def axis_square(self, axis, amplitude, hz):
        self.axis_wave(axis, amplitude, hz, square=True)

    def axis_wave(self, axis, amplitude, hz, *, square=False):
        """Apply a bipolar waveform along one axis with zero transverse demand."""
        with self._sequence_lock:
            if self.layout not in COIL_LAYOUTS:
                raise ValueError('Axial waveforms are available in Helmholtz mode.')
            if axis not in 'xyz' or len(axis) != 1:
                raise ValueError('Choose X, Y or Z.')
            amplitude, hz = float(amplitude), float(hz)
            if not math.isfinite(hz) or not .01 <= hz <= HELMHOLTZ_MAX_HZ:
                raise ValueError(f'Axial waveform frequency must be 0.01-{HELMHOLTZ_MAX_HZ:g} Hz.')
            if not math.isfinite(amplitude) or amplitude <= 0:
                raise ValueError('Peak field must be positive and finite.')
            if self.calibration_active or not self.layout_ready or not self.helm_profile:
                raise ValueError('Connect and apply a measured profile; finish calibration first.')
            if amplitude > self.helm_profile.axis_limits()[axis]:
                raise ValueError('Peak field exceeds the selected axis calibration limit.')
            vector = tuple(float(a == axis) for a in 'xyz')
            waveform = 'axis square' if square else 'axis sine'
            self.last_helm_command = (waveform, axis, amplitude, hz)
            now = time.perf_counter()
            self._display_spec = None
            self._wave_spec = (now, vector, (0, 0, 0), amplitude, hz, waveform, 0.0)
            self._emit_wave_at(now)
            self._ensure_wave_thread()

    def _safe_field(self, x, y, z, amp, hz=None, square=False):
        if self.calibration_active:
            self.last_notice = 'Calibration owns field output; STOP aborts it.'
            return None
        values = [float(v) for v in (x, y, z, amp)]
        if hz is not None:
            values.append(float(hz))
        if not all(math.isfinite(v) for v in values):
            self.stop()
            self.last_notice = 'Field stopped: all field values must be finite.'
            return None
        if self.layout not in COIL_LAYOUTS:
            return values
        if not self.layout_ready or not self.helm_profile:
            self.stop()
            self.last_notice = 'Field blocked: connect and apply a measured Helmholtz profile first.'
            return None
        x, y, z, amp = values[:4]
        axis = VectorMath.normalize((x, y, z))
        if max(abs(v) for v in axis) < 1e-9:
            self.stop()
            self.last_notice = 'Field stopped: choose a nonzero field direction / rotation axis.'
            return None
        max_amp = self.get_helm_field_limit(axis, rotating=hz is not None, square=square)
        limited_amp = max(-max_amp, min(max_amp, amp))
        out = [x, y, z, limited_amp]
        if hz is not None:
            out.append(max(-HELMHOLTZ_MAX_HZ, min(HELMHOLTZ_MAX_HZ, values[4])))
        self.last_notice = (f'Command limited to calibrated current / {HELMHOLTZ_MAX_HZ:g} Hz bounds.' if out != values
                            else f'Helmholtz: measured profile active; rotation limited to {HELMHOLTZ_MAX_HZ:g} Hz.')
        return out

    def _emit_currents(self, currents):
        """Use the ORIGINAL firmware's signed cal factors and normalized f1 vector.

        Original DAC currents are [bx*c0, -bx*c1, by*c2, -by*c3, bz*c4].
        f1(1,1,1,sqrt(3)) makes bx=by=bz=1. With signed factors
        [I0,-I1,I2,-I3,I4], this sets all five requested currents together.
        f1 is static, so changing cal does not cause an intermediate DAC update.
        """
        if not all(math.isfinite(v) for v in currents):
            raise ValueError('Non-finite driver current.')
        limits = self.helm_profile.limits if self.helm_profile else (DRIVER_CURRENT_CAP_A,) * len(CHANNELS)
        scale = min([1.0]+[limit/abs(v) for limit,v in zip(limits,currents) if abs(v)>limit])
        values = [v*scale*sign for v,sign in zip(currents,(1,-1,1,-1,1))]
        self._send('cal ' + ' '.join(f'{v:.7f}' for v in values) + '\nf1 1 1 1 1.7320508076')

    def _emit_field(self, field):
        self._emit_currents(self.helm_profile.currents(*field))

    def f1(self, x, y, z, amp):
        with self._sequence_lock:
            values = self._safe_field(x, y, z, amp)
            if not values:
                return
            axis = VectorMath.normalize(values[:3])
            if self.layout == 'legacy':
                super().f1(*values)
            else:
                self._wave_spec = None
                self.last_helm_command = ('static', *values)
                self._emit_field([v * values[3] for v in axis])
            self._display_spec = ('Static', (time.perf_counter(), axis, (0, 0, 0), values[3], 0, False, 0.0))

    def _start_rotation(self, values, square=False):
        self._display_spec = None
        self.last_helm_command = ('square' if square else 'sinusoid', *values)
        now = time.perf_counter()
        phase = 0.0
        u,v = VectorMath.rotation_basis(values[:3])
        if self._wave_spec is not None:
            old_start,old_u,old_v,old_amp,old_hz,old_square = self._wave_spec[:6]
            old_phase = self._wave_spec[6] if len(self._wave_spec)>6 else 0.0
            phase = (old_phase+2*math.pi*old_hz*(now-old_start)) % (2*math.pi)
            if not square and not old_square:
                normal = VectorMath.normalize(values[:3])
                dot = VectorMath.dot_product(old_u,normal)
                projected = tuple(a-dot*b for a,b in zip(old_u,normal))
                if sum(a*a for a in projected)>1e-8:
                    u=VectorMath.normalize(projected)
                    v=VectorMath.cross_product(normal,u)
        self._wave_spec = (now, u, v, values[3], values[4], square, phase)
        self._emit_wave_at(now)
        self._ensure_wave_thread()

    def _ensure_wave_thread(self):
        if not self._wave_thread or not self._wave_thread.is_alive():
            self._wave_quit.clear()
            self._wave_thread = threading.Thread(target=self._wave_loop, name='HelmholtzPCWave', daemon=True)
            self._wave_thread.start()

    @staticmethod
    def _sample_wave(spec, now, display_max_hz=None):
        start, u, v, amp, hz, waveform = spec[:6]
        if display_max_hz is not None:
            hz = math.copysign(min(abs(hz), display_max_hz), hz)
        if waveform == 'axis square':
            sign = 1 if int(max(0, now-start)*hz*2 + 1e-9) % 2 == 0 else -1
            return tuple(amp * a * sign for a in u)
        phase = (spec[6] if len(spec) > 6 else 0.0) + 2 * math.pi * hz * (now - start)
        if waveform == 'axis sine':
            return tuple(amp * a * math.sin(phase) for a in u)
        c, s = math.cos(phase), math.sin(phase)
        if waveform:
            c, s = (1 if c >= 0 else -1), (1 if s >= 0 else -1)
        return tuple(amp * (a * c + b * s) for a, b in zip(u, v))

    def _emit_wave_at(self, now):
        if self._wave_spec is not None:
            self._emit_field(self._sample_wave(self._wave_spec, now))

    def field_preview(self, now, max_hz):
        if self.driver_error:
            return 'Output unknown', None, 0, None
        if not self.is_connected() or not self.are_drivers_enabled():
            return 'Output off', None, 0, None
        wave = self._wave_spec
        if wave is not None:
            label = {False: 'Sinusoid', True: 'Square', 'axis sine': 'Axis sine', 'axis square': 'Axis square'}[wave[5]]
        elif self._display_spec is not None:
            label, wave = self._display_spec
        else:
            return ('Coil calibration' if self.calibration_active else 'No field command'), None, 0, None
        return label, abs(wave[3]), wave[4], self._sample_wave(wave, now, max_hz)

    def _display_legacy_rotation(self, values, started, square=False):
        axis, amplitude, hz = values[:3], values[3], values[4]
        u, v = VectorMath.rotation_basis(axis)
        self._display_spec = ('Square' if square else 'Sinusoid', (started, u, v, amplitude, hz, square, 0.0))

    def _wave_loop(self):
        while not self._wave_quit.is_set():
            try:
                with self._sequence_lock:
                    if self._wave_spec is not None:
                        axial = self._wave_spec[5] in ('axis sine', 'axis square')
                        if not self.is_connected() or (axial and not self.are_drivers_enabled()):
                            self.stop()
                        else:
                            self._emit_wave_at(time.perf_counter())
            except Exception as exc:
                self.last_notice = f'PC waveform stopped: {exc}'
                try:
                    self.stop()
                    self.drivers_off()
                except Exception:
                    pass
            # Host scheduling is approximate; phase is always computed from the
            # monotonic clock, rather than accumulating requested sleep durations.
            self._wave_quit.wait(.005 if self._wave_spec is not None else .05)

    def f2(self, x, y, z, amp, hz):
        with self._sequence_lock:
            values = self._safe_field(x, y, z, amp, hz)
            if values:
                if self.layout == 'legacy':
                    started = time.perf_counter()
                    super().f2(*values)
                    self._display_legacy_rotation(values, started)
                else:
                    self._start_rotation(values)

    def f3(self, x, y, z, amp, hz):
        with self._sequence_lock:
            values = self._safe_field(x, y, z, amp, hz, square=True)
            if values:
                if self.layout == 'legacy':
                    started = time.perf_counter()
                    super().f3(*values)
                    self._display_legacy_rotation(values, started, square=True)
                else:
                    self._start_rotation(values, square=True)

    def single_coil_amps(self, channel, amps):
        amps = float(amps)
        if channel not in CHANNELS or not math.isfinite(amps):
            raise ValueError('Choose a valid driver and finite current.')
        if self.layout in COIL_LAYOUTS:
            if not self.layout_ready:
                raise ValueError('Connect to matching firmware first.')
            limits = self.helm_profile.limits if self.helm_profile else (DRIVER_CURRENT_CAP_A,) * len(CHANNELS)
            if abs(amps) > limits[CHANNELS.index(channel)]:
                raise ValueError('Test current exceeds this driver limit.')
        with self._sequence_lock:
            self._wave_spec = None
            self._display_spec = None
            return super().single_coil_amps(channel, amps)
