"""Single-axis waveform controls and guided sensor/coil checks (existing firmware)."""
import math
import statistics
import time
import customtkinter as ctk
from helmholtz_profile import HelmholtzProfile, COIL_LAYOUTS, CHANNELS, DRIVER_CURRENT_CAP_A, HELMHOLTZ_MAX_HZ

AXIAL_WAVE_MODES = ('Axis sine', 'Axis square')


def direction_response(means, axis, expected, sources, signs):
    """Compare +/- pulses after subtracting the field-off baseline."""
    zero, plus, minus = means
    positive = [p-z for p, z in zip(plus, zero)]
    negative = [n-z for n, z in zip(minus, zero)]
    response = [(p-n)/2 for p, n in zip(positive, negative)]
    dominant = max(range(3), key=lambda i: abs(response[i]))
    peak = abs(response[dominant])
    leakage = max(abs(v) for i, v in enumerate(response) if i != dominant) / max(peak, 1e-9)
    reversal = max(abs(p+n) for p, n in zip(positive, negative)) / max(peak, 1e-9)
    clear = peak >= .01 and leakage <= .25 and reversal <= .3
    mapped = [sign*response['xyz'.index(source)] for source, sign in zip(sources, signs)]
    observed_axis = max(range(3), key=lambda i: abs(mapped[i]))
    observed_sign = 1 if mapped[observed_axis] > 0 else -1
    return dict(positive=positive, negative=negative, response=response, mapped=mapped,
                source='xyz'[dominant], peak=peak, clear=clear, leakage=leakage,
                reversal=reversal, observed='XYZ'[observed_axis], sign=observed_sign,
                matched=clear and observed_axis == 'xyz'.index(axis) and observed_sign == expected)


class GuidedHelmholtzMixin:
    @property
    def coil_wiring(self):
        return self.mag.coil_wiring

    def pair_targets(self):
        axes = self.coil_wiring.axes
        return [f'{axis.upper()} pair (calibrated)' for axis in 'xyz' if axes.count(axis) == 2]

    def refresh_coil_wiring(self):
        labels = self.coil_wiring.labels
        for widget, label in zip(self.coil_labels, labels):
            widget.configure(text=label)
        self.direction_target.configure(values=[*labels, *self.pair_targets()])
        self.direction_target.set(labels[0])
        self.direction_target_changed()
        self.refresh_direction_history()

    def build_guided_calibration(self):
        self.direction_results = {}
        self.sequence_controls = []
        frame = ctk.CTkScrollableFrame(self.tab_dynamic)
        self.helm_calibration_frame = frame
        ctk.CTkLabel(frame, text='Helmholtz setup and calibration', font=('Segoe UI', 21, 'bold')).pack(anchor='w', padx=16, pady=8)
        ctk.CTkLabel(frame, text='Connect the Teensy, secure the TMAG at the coil center, and keep its orientation fixed.',
                    wraplength=640, justify='left').pack(anchor='w', padx=16)
        self.setup_direction_guide(frame)
        self.setup_custom_wiring(frame)
        self.setup_sequence_card(frame)
        self.manual_toggle = ctk.CTkButton(frame, text='Show manual slopes and current limits', command=self.toggle_manual_calibration)
        self.manual_toggle.pack(anchor='w', padx=12, pady=8)
        self.manual_calibration = ctk.CTkFrame(frame)
        table = self.manual_calibration
        for col, text in enumerate(('Driver', 'Signed mT/A', 'Limit / A', 'Quick check')):
            ctk.CTkLabel(table, text=text).grid(row=0, column=col, padx=8)
        self.slope_entries, self.limit_entries, self.coil_labels = [], [], []
        for i, (name, limit) in enumerate(zip(self.coil_wiring.labels, self.coil_wiring.default_limits)):
            label = ctk.CTkLabel(table, text=name)
            label.grid(row=i+1, column=0, padx=8, pady=4)
            self.coil_labels.append(label)
            slope = ctk.CTkEntry(table, width=90, placeholder_text='measure')
            slope.grid(row=i+1, column=1, padx=5)
            entry = ctk.CTkEntry(table, width=65)
            entry.insert(0, str(limit))
            entry.grid(row=i+1, column=2, padx=5)
            button = ctk.CTkButton(table, text='Measure +/-', width=110, command=lambda idx=i: self.start_capture(idx))
            button.grid(row=i+1, column=3, padx=5, pady=4)
            self.slope_entries.append(slope)
            self.limit_entries.append(entry)
            self.sequence_controls.extend([slope, entry, button])
        ctk.CTkLabel(table, text='Quick-check driver A (0.05-1):').grid(row=6, column=0, columnspan=2, padx=8)
        self.test_amps = ctk.CTkEntry(table, width=65)
        self.test_amps.insert(0, '0.5')
        self.test_amps.grid(row=6, column=2, padx=5, pady=8)
        self.sequence_controls.append(self.test_amps)
        ctk.CTkLabel(table, text=f'Current limits are adjustable up to {DRIVER_CURRENT_CAP_A:g} A total per driver. Signed slopes compensate coil polarity.\n'
                    'Quick checks fill individual rows; the automatic sequence also validates combined fields.',
                    wraplength=620, justify='left').grid(row=7, column=0, columnspan=4, padx=8, pady=8)
        apply_button = ctk.CTkButton(table, text='Apply manual values', command=self.apply_entries)
        apply_button.grid(row=8, column=0, columnspan=4, padx=8, pady=8)
        self.sequence_controls.append(apply_button)
        self.helm_calibration_footer = ctk.CTkFrame(self.tab_dynamic, fg_color='#ffffff', border_width=1, border_color='#dce5ed')
        actions = ctk.CTkFrame(self.helm_calibration_footer, fg_color='transparent')
        actions.pack(padx=8, pady=(8, 3))
        for label, fn in [('Calibrate all five', self.start_sequence), ('Save profile', self.save_profile),
                          ('Load + apply profile', self.load_profile), ('STOP / OFF', self.abort_capture)]:
            button = ctk.CTkButton(actions, text=label, command=fn, width=135)
            button.pack(side='left', padx=4)
            if label != 'STOP / OFF':
                self.sequence_controls.append(button)
        self.coil_status = ctk.CTkLabel(self.helm_calibration_footer, text='Start with step 1 if sensor alignment or wiring changed.',
                                      height=20, wraplength=640, justify='left')
        self.coil_status.pack(padx=12, pady=(0, 5))

    def toggle_manual_calibration(self):
        shown = bool(self.manual_calibration.winfo_manager())
        if shown:
            self.manual_calibration.pack_forget()
        else:
            self.manual_calibration.pack(fill='x', padx=8, pady=4)
        self.manual_toggle.configure(text=('Show' if shown else 'Hide') + ' manual slopes and current limits')

    def setup_direction_guide(self, parent):
        card = ctk.CTkFrame(parent, fg_color='#eef3fb')
        self.direction_guide_card = card
        card.pack(fill='x', padx=8, pady=8)
        ctk.CTkLabel(card, text='1. Coil diagnostics', font=('Segoe UI', 17, 'bold')).pack(anchor='w', padx=16, pady=(12, 3))
        ctk.CTkLabel(card, text='Test each driver to check sensor alignment and coil polarity.\n'
                    'Connect the Teensy, then run each test before calibration. Each test measures both polarities and turns the drivers off.',
                    wraplength=630, justify='left', anchor='w').pack(fill='x', padx=16)
        row = ctk.CTkFrame(card, fg_color='transparent'); row.pack(fill='x', padx=16, pady=6)
        row.grid_columnconfigure(0, weight=1)
        self.direction_target = ctk.CTkOptionMenu(row, values=[*self.coil_wiring.labels, *self.pair_targets()], command=self.direction_target_changed, width=205)
        self.direction_target.grid(row=0, column=0, sticky='ew', padx=(0, 8))
        self.direction_current_unit = ctk.CTkLabel(row, text='A per X coil')
        self.direction_current_unit.grid(row=0, column=1, padx=5)
        self.direction_amps = ctk.CTkEntry(row, width=65); self.direction_amps.insert(0, '0.5')
        self.direction_amps.grid(row=0, column=2, padx=(0, 6))
        ctk.CTkLabel(row, text='0.05-5 A').grid(row=0, column=3)
        self.direction_current_note = ctk.CTkLabel(card, text='', wraplength=560,
                                                  anchor='w', justify='left', text_color='#64748b')
        self.direction_current_note.pack(fill='x', padx=16)
        row = ctk.CTkFrame(card, fg_color='transparent'); row.pack(fill='x', padx=16, pady=4)
        ctk.CTkLabel(row, text='Expected field for +current:').pack(side='left', padx=(0, 6))
        self.direction_expected = ctk.CTkOptionMenu(row, values=['+X', '-X'], width=75)
        self.direction_expected.pack(side='left', padx=(0, 8))
        self.direction_target_changed()
        self.direction_start = ctk.CTkButton(row, text='Test selected coil / pair', command=self.start_direction_check, width=180)
        self.direction_start.pack(side='left')
        self.direction_status = ctk.CTkLabel(card, text='Choose the expected direction using the physical coil-frame arrows.',
                                            wraplength=630, anchor='w', justify='left')
        self.direction_status.pack(fill='x', padx=16, pady=5)
        self.direction_history = ctk.CTkLabel(card, text='', wraplength=580, anchor='w', justify='left')
        self.direction_history.pack(fill='x', padx=16, pady=(4, 0))
        self.refresh_direction_history()
        ctk.CTkLabel(card, text='Sensor mapping: system axis = sign x raw sensor axis', anchor='w').pack(fill='x', padx=16, pady=(8, 0))
        self.sensor_axis_choices, self.sign_choices = [], []
        row = ctk.CTkFrame(card, fg_color='transparent'); row.pack(fill='x', padx=16, pady=5)
        for axis, source, sign in zip('XYZ', 'YZX', ('1', '-1', '-1')):
            ctk.CTkLabel(row, text=axis + ' =').pack(side='left', padx=(0, 4))
            choice = ctk.CTkOptionMenu(row, values=['1', '-1'], width=58, command=self.sensor_sign_changed)
            choice.set(sign); choice.pack(side='left', padx=(0, 4)); self.sign_choices.append(choice)
            source_choice = ctk.CTkOptionMenu(row, values=['X', 'Y', 'Z'], width=58, command=self.sensor_sign_changed)
            source_choice.set(source); source_choice.pack(side='left', padx=(0, 12)); self.sensor_axis_choices.append(source_choice)
        detect = ctk.CTkButton(card, text='Use detected sensor axes (after X, Y and Z tests)', command=self.use_detected_sensor_axes)
        detect.pack(anchor='w', padx=16, pady=5)
        ctk.CTkLabel(card, text='The tests detect axis alignment. Set signs from your physical +X / +Y / +Z reference.\n'
                    'A reading alone cannot distinguish sensor reversal from reversed coil wiring.\n'
                    'Mapping changes clear calibration. Recalibrate after moving the sensor or changing wiring.',
                    wraplength=630, justify='left', anchor='w', text_color='#64748b').pack(fill='x', padx=16, pady=(0, 12))
        self.sequence_controls.extend([self.direction_target, self.direction_amps, self.direction_expected,
            self.direction_start, detect, *self.sign_choices, *self.sensor_axis_choices])

    def direction_target_changed(self, _value=None):
        target = self.direction_target.get()
        labels = self.coil_wiring.labels
        axis = self.coil_wiring.axes[labels.index(target)].upper() if target in labels else target[0]
        axis = axis or 'X'
        self.direction_expected.configure(values=['+'+axis, '-'+axis])
        self.direction_expected.set('+'+axis)
        is_x_pair = self.mag.layout == 'helmholtz' and target == self.coil_wiring.labels[0]
        self.direction_current_unit.configure(text='A per X coil' if is_x_pair else 'Driver A')
        self.direction_current_note.configure(
            text='MD1 sends twice the entered current. Per-coil current assumes equal sharing.'
            if is_x_pair else 'The entered current is in driver amps.')

    def selected_sensor_axes(self):
        axes = [e.get().lower() for e in self.sensor_axis_choices]
        if sorted(axes) != ['x', 'y', 'z']:
            raise ValueError('Use each raw sensor axis once in the X / Y / Z mapping.')
        return axes

    def start_direction_check(self):
        if self.capture or self.sequence:
            self.direction_status.configure(text='Finish or stop the current test first.')
            return
        try:
            if self.mag.layout not in COIL_LAYOUTS or not self.mag.is_connected() or not self.mag.layout_ready:
                raise ValueError('Select Helmholtz and connect to the Teensy first.')
            self.mag.require_tmag()
            sources = self.selected_sensor_axes()
            signs = [int(e.get()) for e in self.sign_choices]
            target = self.direction_target.get()
            is_x_pair = self.mag.layout == 'helmholtz' and target == self.coil_wiring.labels[0]
            amps = float(self.direction_amps.get())
            if not math.isfinite(amps) or not .05 <= amps <= 5:
                unit = 'A per X coil' if is_x_pair else 'driver A'
                raise ValueError(f'Direction-test current must be 0.05-5 {unit}.')
            driver_amps = 2 * amps if is_x_pair else amps
            current_label = (f'{amps:g} A/coil estimated ({driver_amps:g} A MD1 total)'
                             if is_x_pair else f'{amps:g} driver A')
            wiring = self.coil_wiring
            if target in wiring.labels:
                index = wiring.labels.index(target); axis = wiring.axes[index]
                currents = [driver_amps if i == index else 0 for i in range(5)]
            else:
                axis = target[0].lower()
                profile = self.mag.helm_profile
                if not profile or profile.sensor_axes != sources or profile.sensor_signs != signs:
                    raise ValueError('Combined pair tests need an applied profile matching this sensor mapping. Test individual drivers first.')
                currents = [coefficient if driver_axis == axis else 0
                            for coefficient, driver_axis in zip(profile.coefficients, wiring.axes)]
                scale = amps / max(abs(v) for v in currents)
                currents = [v*scale for v in currents]
            limits = [float(e.get()) for e in self.limit_entries]
            HelmholtzProfile([1]*5, limits, signs, sources, layout=self.mag.layout, driver_loads=self.mag.driver_loads)
            if self.mag.helm_profile:
                limits = [min(a, b) for a, b in zip(limits, self.mag.helm_profile.limits)]
            if any(abs(v) > limit+1e-9 for v, limit in zip(currents, limits)):
                if is_x_pair:
                    raise ValueError(f'MD1 needs {driver_amps:g} A total, above its {limits[0]:g} A driver limit. '
                                     f'Enter at most {limits[0]/2:g} A per X coil.')
                raise ValueError('Test current exceeds a driver limit. Reduce test amps.')
            self.keyboard_control.stop(); self.keyboard_adjust_active.clear(); self.dualsense.stop()
            self.mag.stop(); self.mag.drivers_off()
            self.direction_results.pop(target, None)
            self.refresh_direction_history()
            self.mag.calibration_active = True
            self.capture = dict(kind='direction', target=target, axis=axis, sources=sources, signs=signs,
                expected=1 if self.direction_expected.get().startswith('+') else -1,
                current_label=current_label, currents=currents, stage=0, means=[],
                stop_generation=self.mag.stop_generation, off_generation=self.mag.driver_off_generation)
            self.capture_generation += 1
            for control in self.sequence_controls: control.configure(state='disabled')
            self.direction_phase(self.capture_generation)
        except Exception as exc:
            if self.capture: self.abort_capture(str(exc))
            self.direction_status.configure(text=str(exc))

    def direction_phase(self, generation):
        if not self.capture or generation != self.capture_generation: return
        try:
            c = self.capture
            self.check_direction_capture(c)
            # Stage 0 samples output OFF. Stages 1/2 apply opposite currents.
            if c['stage']:
                sign = 1 if c['stage'] == 1 else -1
                currents = [sign*v for v in c['currents']]
                labels = self.coil_wiring.labels
                if c['target'] in labels:
                    i = labels.index(c['target'])
                    self.mag.single_coil_amps(CHANNELS[i], currents[i])
                else:
                    self.mag._emit_currents(currents)
                if not self.mag.drivers_on(): raise ValueError('Drivers did not acknowledge ON.')
                self.set_driver_ui_state(True)
            sample = self.mag.get_latest_coil_field()
            c.update(start=time.monotonic(), samples=[], timestamp=sample['timestamp_us'])
            phase = ('field OFF', '+current', '-current')[c['stage']]
            self.direction_status.configure(text=f"Testing {c['target']}: {phase} ({c['stage']+1}/3)...")
            self.after(50, lambda: self.direction_tick(generation))
        except Exception as exc:
            self.abort_capture(str(exc)); self.direction_status.configure(text=str(exc))

    def check_direction_capture(self, c):
        if (not self.mag.is_connected() or self.mag.stop_generation != c['stop_generation']
                or self.mag.driver_off_generation != c['off_generation']):
            raise ValueError('Direction test stopped by STOP, Drivers OFF or disconnect.')
        if c['stage'] and not self.mag.are_drivers_enabled():
            # Before issuing the first command in a stage drivers are OFF.
            if c.get('sampling', False): raise ValueError('Drivers became disabled during the test.')

    def direction_tick(self, generation):
        if not self.capture or generation != self.capture_generation: return
        try:
            c = self.capture; c['sampling'] = True
            self.check_direction_capture(c)
            elapsed = time.monotonic()-c['start']
            sample = self.mag.get_latest_coil_field()
            timestamp = sample['timestamp_us']
            fresh = timestamp != 0 and 0 < ((timestamp-c['timestamp']) & 0xffffffff) < 0x80000000
            if .6 <= elapsed <= 1.4 and fresh:
                values = tuple(float(sample[f'sensor_{a}_mT']) for a in 'xyz')
                if not all(math.isfinite(v) for v in values): raise ValueError('Invalid sensor samples. Check the TMAG stream.')
                c['samples'].append(values)
            c['timestamp'] = timestamp
            if elapsed < 1.4:
                self.after(50, lambda: self.direction_tick(generation)); return
            if len(c['samples']) < 8: raise ValueError('Not enough fresh raw TMAG samples. Check the sensor stream and retry.')
            c['means'].append(tuple(statistics.mean(row[i] for row in c['samples']) for i in range(3)))
            self.mag._send('stop'); self.mag.drivers_off()
            c['off_generation'] = self.mag.driver_off_generation
            self.set_driver_ui_state(False); c['sampling'] = False
            if c['stage'] < 2:
                c['stage'] += 1
                self.after(300, lambda: self.direction_phase(generation)); return
            result = direction_response(c['means'], c['axis'], c['expected'], c['sources'], c['signs'])
            self.direction_results[c['target']] = dict(result, axis=c['axis'], current_label=c['current_label'])
            raw = lambda values: '   '.join(f'{a} {v:+.3f}' for a, v in zip('XYZ', values))
            if not result['clear']:
                verdict = 'Unclear response: weak field, mixed axes or poor polarity reversal. Check sensor centering, alignment and wiring; retry.'
            elif result['observed'].lower() != c['axis']:
                verdict = f"Axis mismatch: raw sensor {result['source'].upper()} responds most. Review the sensor mapping below."
            elif result['matched']:
                verdict = 'Direction matches the expected physical reference.'
            else:
                verdict = 'Polarity is opposite to your expected reference. Verify sensor signs and coil leads. Signed calibration can compensate; retest after rewiring.'
            message = (f"{c['target']} at {c['current_label']} | drivers OFF\n"
                f"Raw change for +current / mT: {raw(result['positive'])}\n"
                f"Raw change for -current / mT: {raw(result['negative'])}\n"
                f"Mapped +/- response / mT: {raw(result['mapped'])}\n{verdict}")
            self.abort_capture('Direction check complete. Drivers OFF. Continue with sensor mapping or step 2.')
            self.direction_status.configure(text=message)
            self.refresh_direction_history()
        except Exception as exc:
            self.abort_capture(str(exc)); self.direction_status.configure(text=str(exc))

    def refresh_direction_history(self):
        lines = ['Coil results for positive driver current']
        targets = [*self.coil_wiring.labels, *(target for target in self.pair_targets() if target in self.direction_results)]
        for target in targets:
            result = self.direction_results.get(target)
            if result is None:
                lines.append(f'{target}: awaiting test')
            elif result['clear']:
                source = result['source']
                sign = '+' if result['response']['xyz'.index(source)] > 0 else '−'
                mapped_sign = '+' if result['sign'] > 0 else '−'
                lines.append(f"{target} at {result['current_label']}: raw {sign}{source.upper()}, "
                             f"mapped {mapped_sign}{result['observed']} ({result['peak']:.3g} mT)")
            else:
                lines.append(f"{target} at {result['current_label']}: unclear. Check the sensor and retest.")
        self.direction_history.configure(text='\n'.join(lines))

    def use_detected_sensor_axes(self):
        try:
            if self.capture or self.sequence: raise ValueError('Stop the running test first.')
            axes = []
            for axis in 'xyz':
                results = [r for r in self.direction_results.values() if r['axis'] == axis and r['clear']]
                sources = {r['source'] for r in results}
                if len(sources) != 1: raise ValueError(f'Test system {axis.upper()} first; its clear coil results must agree on one raw sensor axis.')
                axes.append(sources.pop())
            if len(set(axes)) != 3: raise ValueError('Detected axes overlap. Check sensor alignment and test again.')
            for choice, axis in zip(self.sensor_axis_choices, axes): choice.set(axis.upper())
            self.sensor_sign_changed(None)
            self.direction_status.configure(text='Detected sensor axes applied. Verify signs against the physical arrows, then run step 2. Calibration cleared.')
        except Exception as exc:
            self.direction_status.configure(text=str(exc))

    def setup_axial_wave_controls(self):
        self.axial_wave_row = ctk.CTkFrame(self.basic_controls_card, fg_color='transparent')
        ctk.CTkLabel(self.axial_wave_row, text='Field axis').pack(side='left', padx=(0, 10))
        self.field_axis = ctk.CTkOptionMenu(self.axial_wave_row, values=['X', 'Y', 'Z'], width=80,
                                          command=self.on_basic_mode_change)
        self.field_axis.pack(side='left', padx=(0, 12))
        ctk.CTkLabel(self.axial_wave_row, text=f'±peak along the selected axis, 0.01–{HELMHOLTZ_MAX_HZ:g} Hz',
                     justify='left').pack(side='left')
        self.axial_mode_hint = ctk.CTkLabel(self.basic_controls_card,
            text='Sinusoid and Square rotate in a plane. Axis sine and Axis square oscillate along one axis.',
            wraplength=600, justify='left', anchor='w', text_color='#64748b')

    def is_axial_wave(self):
        return self.mag.layout in COIL_LAYOUTS and self.wave_mode.get() in AXIAL_WAVE_MODES

    def on_basic_mode_change(self, _value=None):
        if hasattr(self, 'axial_wave_row'):
            axis_mode = self.is_axial_wave()
            widgets = [self.radio_cart, self.radio_sph, self.lbl_v1, self.lbl_v2, self.lbl_v3,
                       self.entry_v1, self.entry_v2, self.entry_v3]
            for widget in widgets:
                if axis_mode: widget.grid_remove()
                else: widget.grid()
            if axis_mode: self.axial_wave_row.grid(row=5, column=0, rowspan=3, columnspan=6, sticky='ew', padx=18, pady=12)
            else: self.axial_wave_row.grid_remove()
            if self.mag.layout in COIL_LAYOUTS: self.axial_mode_hint.grid(row=10, column=0, columnspan=6, sticky='ew', padx=18, pady=(0, 10))
            else: self.axial_mode_hint.grid_remove()
        super().on_basic_mode_change(_value)

    def update_basic_visualization(self):
        if self.is_axial_wave() and hasattr(self, 'field_axis'):
            axis = tuple(int(a == self.field_axis.get()) for a in 'XYZ')
            self.visualization.update_state(axis=axis, is_rotating=False, mode_label=self.wave_mode.get())
        else:
            super().update_basic_visualization()

    def update_basic_calibrated_limit(self):
        if self.is_axial_wave() and hasattr(self, 'field_axis'):
            profile = self.mag.helm_profile
            axis = self.field_axis.get()
            text = (f'Max peak on {axis}: {profile.axis_limits()[axis.lower()]:.3g} mT | 0.01-{HELMHOLTZ_MAX_HZ:g} Hz'
                    if profile else 'Calibration required before field control')
            self.lbl_basic_limit.configure(text=text, text_color='#1b6e36' if profile else '#64748b')
        else:
            super().update_basic_calibrated_limit()

    def run_axial_wave(self):
        try:
            if self.capture or self.sequence: raise ValueError('Finish or stop calibration first.')
            if not self.mag.is_connected() or not self.mag.are_drivers_enabled():
                raise ValueError('Connect and turn Drivers ON before running an axial waveform.')
            mode = self.wave_mode.get()
            axis = self.field_axis.get()
            amplitude, hz = float(self.entry_amp.get()), float(self.entry_hz.get())
            self.keyboard_control.stop(); self.keyboard_adjust_active.clear(); self.dualsense.stop()
            self.mag.axis_wave(axis.lower(), amplitude, hz, square=(mode == 'Axis square'))
            self.basic_field_command_mode = mode
            self.update_basic_visualization()
            self.lbl_basic_status.configure(text=f'{mode}: {axis} only, ±{amplitude:g} mT peak, {hz:g} Hz.', text_color='#1b6e36')
        except (ValueError, RuntimeError) as exc:
            self.lbl_basic_status.configure(text=str(exc), text_color='#c62828')
