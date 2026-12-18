"""Extended GUI entry point. All original tabs and controller libraries are kept."""
import os
import sys
# Windowed Python / PyInstaller builds have no console streams. Some GUI and
# HID dependencies write diagnostics during import, before Tk is initialized.
if sys.stdout is None:
    sys.stdout = open(os.devnull, 'w')
if sys.stderr is None:
    sys.stderr = open(os.devnull, 'w')
import math
import time
import statistics
import queue
import json
from pathlib import Path
from tempfile import NamedTemporaryFile
from responsive_ui import ResponsiveUIMixin, install_theme
from keyboard_focus import KeyboardFocusMixin
from helmholtz_sequence import AutomaticCalibration, new_run_path
from tkinter import filedialog
import customtkinter as ctk
import GUI_Test3 as original
from GUI_Helper_DualSense_Lib import DUALSENSE_SETTINGS
from helmholtz_backend import LayoutController
from helmholtz_guided import AXIAL_WAVE_MODES, GuidedHelmholtzMixin
from smooth_dualsense import SmoothDualSenseManager, DrivingSettings
from helmholtz_profile import (HelmholtzProfile, CHANNELS, COIL_LAYOUTS, CUSTOM_LAYOUT,
                               DRIVER_CURRENT_CAP_A, HELMHOLTZ_MAX_HZ, LOAD_OPTIONS,
                               MODE_LABELS, validate_driver_loads)

original.MagneticControllerLib = LayoutController
original.DualSenseManager = SmoothDualSenseManager
LEGACY_DS_SETTINGS = DUALSENSE_SETTINGS.copy()


class HelmholtzControlSystem(GuidedHelmholtzMixin, KeyboardFocusMixin, ResponsiveUIMixin, original.MagneticControlSystem):
    def __init__(self):
        self.sequence = None
        self.sequence_events = queue.Queue()
        self.capture = None
        self.capture_generation = 0
        install_theme()
        super().__init__()
        self.title('Magnetic Control System | Legacy + Helmholtz')
        self.active_mode = 'legacy'
        self.mode_states = {'legacy': self.snapshot_mode()}
        self.legacy_calibration_widgets = list(self.tab_dynamic.winfo_children())
        self.tabview.rename('Dynamic Calibration', 'Calibration')
        self.tabview.move(1, 'Calibration')
        self.setup_mode_header()
        self.presets = {}
        for layout in COIL_LAYOUTS:
            path = original.bundled_resource_path(f'assets/{layout}.json')
            profile = HelmholtzProfile.load(path)
            if profile.layout != layout:
                raise ValueError(f'Unexpected calibration layout in {path.name}')
            self.presets[layout] = profile
        self.load_custom_wiring()
        self.setup_coil_tab()
        self.setup_helm_basic_summary()
        self.legacy_keyboard_hint = self.lbl_kb_info.cget('text')
        self.legacy_ds_instructions = self.lbl_ds_instructions.cget('text')
        self.select_layout(MODE_LABELS['helmholtz'])
        self.tabview.set('Basic')
        self.finish_ui_layout()
        self.setup_driving_settings()
        self.setup_keyboard_focus()
        self.poll_layout_notice()

    def setup_coil_tab(self):
        self.build_guided_calibration()

    def setup_sequence_card(self, parent):
        card = ctk.CTkFrame(parent,fg_color='#eaf5f1',border_width=1,border_color='#cfe6dd')
        card.pack(fill='x',padx=8,pady=8)
        ctk.CTkLabel(card,text='2. Calibrate all five drivers',font=('Segoe UI',17,'bold')).pack(anchor='w',padx=16,pady=(12,3))
        ctk.CTkLabel(card,text='Sweep all five drivers, fit their response, then check combined static fields.\nFull sequence also checks both rotation directions in XY, XZ and YZ at 0.1-5 Hz.',
            wraplength=680,justify='left',anchor='w',font=('Segoe UI',12),text_color='#64748b').pack(fill='x',padx=16,pady=(0,8))
        row=ctk.CTkFrame(card,fg_color='transparent');row.pack(fill='x',padx=16,pady=4)
        row.grid_columnconfigure(2,weight=1)
        ctk.CTkLabel(row,text='Sweep peak / A').grid(row=0,column=0,padx=(0,8))
        self.sequence_peak=ctk.CTkEntry(row,width=75,height=34);self.sequence_peak.insert(0,'1.0')
        self.sequence_peak.grid(row=0,column=1,padx=(0,12))
        self.sequence_suite=ctk.CTkOptionMenu(row,width=260,height=34,
            values=['Static calibration + checks (~2 min)','Full: static + rotations (~7 min)'])
        self.sequence_suite.grid(row=0,column=2,sticky='ew')
        actions=ctk.CTkFrame(card,fg_color='transparent');actions.pack(fill='x',padx=16,pady=6)
        actions.grid_columnconfigure((0,1),weight=1)
        self.sequence_start=ctk.CTkButton(actions,text='Calibrate all five drivers',command=self.start_sequence,height=36)
        self.sequence_start.grid(row=0,column=0,sticky='ew',padx=(0,5))
        ctk.CTkButton(actions,text='Stop sequence / drivers OFF',command=self.abort_capture,
            fg_color='#c43e4a',hover_color='#a9313c',height=36).grid(row=0,column=1,sticky='ew',padx=(5,0))
        self.sequence_status=ctk.CTkLabel(card,text='Choose a results folder, then calibration runs automatically. A passing profile is saved and applied.\nDrivers end OFF. Start with static checks; use Full later to validate rotations.',
            wraplength=680,justify='left',anchor='w',font=('Segoe UI',11),text_color='#64748b')
        self.sequence_status.pack(fill='x',padx=16,pady=(0,10))
        self.sequence_controls.extend([self.sequence_peak,self.sequence_suite,self.sequence_start])

    def start_sequence(self):
        try:
            if self.capture or self.sequence:
                raise ValueError('Finish or stop the current calibration first.')
            if self.mag.layout not in COIL_LAYOUTS or not self.mag.is_connected() or not self.mag.layout_ready:
                raise ValueError('Select Helmholtz and connect to the existing Teensy firmware first.')
            self.mag.require_tmag()
            peak = float(self.sequence_peak.get())
            limits = [float(entry.get()) for entry in self.limit_entries]
            signs = [int(entry.get()) for entry in self.sign_choices]
            sensor_axes = self.selected_sensor_axes()
            # Validate before presenting the folder dialog or energizing hardware.
            HelmholtzProfile([1]*5, limits, signs, sensor_axes, layout=self.mag.layout, driver_loads=self.mag.driver_loads)
            if not math.isfinite(peak) or not .1 <= peak <= DRIVER_CURRENT_CAP_A:
                raise ValueError(f'Sweep peak must be 0.1-{DRIVER_CURRENT_CAP_A:g} driver A. Each row limit also applies.')
            folder = filedialog.askdirectory(title='Choose parent folder for automatic calibration data')
            if not folder:
                return
            self.keyboard_control.stop()
            self.keyboard_adjust_active.clear()
            self.dualsense.stop()
            self.mag.stop()
            self.mag.drivers_off()
            self.sequence = AutomaticCalibration(self.mag, new_run_path(folder), peak, limits, signs,
                rotations=self.sequence_suite.get().startswith('Full'), notify=self.sequence_events.put, sensor_axes=sensor_axes)
            self.mag.calibration_active = True
            for control in self.sequence_controls:
                control.configure(state='disabled')
            self.sequence_status.configure(text='Starting sequence. Other field commands are blocked; STOP remains available.')
            self.sequence.start()
            self.after(100, self.poll_sequence)
        except Exception as exc:
            self.sequence_status.configure(text=str(exc))

    def poll_sequence(self):
        while not self.sequence_events.empty():
            event = self.sequence_events.get_nowait()
            if event['kind'] == 'progress':
                self.sequence_status.configure(text=event['text'])
                self.set_driver_ui_state(self.mag.are_drivers_enabled())
            elif event['kind'] == 'done':
                self.sequence = None
                self.set_driver_ui_state(False)
                for control in self.sequence_controls:
                    control.configure(state='normal')
                if event['passed']:
                    profile = event['profile']
                    for entry, value in zip(self.slope_entries, profile.slopes):
                        self.set_entry(entry, str(value))
                    for entry, value in zip(self.limit_entries, profile.limits):
                        self.set_entry(entry, str(value))
                    message = 'Sequence passed. Measured profile saved and applied; drivers OFF. '
                else:
                    message = 'Sequence ' + event['report']['status'] + ': ' + event['report'].get('error', event['report'].get('cleanup_error', event['report'].get('save_error', 'review report'))) + '. '
                self.sequence_status.configure(text=message + 'Results: ' + event['output'])
                self.coil_status.configure(text=('Ready: calibration saved and applied. Turn Drivers ON to use field controls in Basic.' if event['passed'] else message))
                self.mag.last_notice = message
                self.refresh_helm_summary()
                self.update_basic_calibrated_limit()
        if self.sequence:
            self.after(100, self.poll_sequence)

    def finish_close_after_sequence(self):
        if self.sequence and not self.sequence.finished:
            self.after(100, self.finish_close_after_sequence)
        else:
            super().on_close()

    def setup_mode_header(self):
        ResponsiveUIMixin.setup_mode_header(self)
        self.coil_diagnostics_button = ctk.CTkButton(
            self.title_card, text='Coil diagnostics', command=self.open_coil_diagnostics)
        self.coil_diagnostics_button.grid(row=1, column=1, sticky='e', padx=16, pady=(4, 0))
        self.coil_diagnostics_button.grid_remove()

    def open_coil_diagnostics(self):
        self.tabview.set('Calibration')
        self.keyboard_tab_changed()
        self.helm_calibration_frame._parent_canvas.yview_moveto(0)

    def custom_wiring_path(self):
        app_data = Path(os.environ.get('LOCALAPPDATA') or Path.home())
        return app_data / 'MagneticControlHelmholtz' / 'custom_wiring.json'

    def load_custom_wiring(self):
        try:
            self.mag.set_custom_driver_loads(json.loads(self.custom_wiring_path().read_text(encoding='utf-8')))
        except FileNotFoundError:
            self.mag.set_custom_driver_loads(self.presets[CUSTOM_LAYOUT].driver_loads)
        except (ValueError, OSError) as exc:
            self.mag.last_notice = f'Could not read saved custom wiring: {exc}'

    def setup_custom_wiring(self, parent):
        self.custom_wiring_card = ctk.CTkFrame(parent, fg_color='#e7f1ea')
        card = self.custom_wiring_card
        ctk.CTkLabel(card, text='Custom driver mapping', font=('Segoe UI', 17, 'bold')).pack(anchor='w', padx=12, pady=(8, 0))
        ctk.CTkLabel(card, text='While disconnected, assign one same-axis pair and four individual coils.',
                     wraplength=540, justify='left').pack(anchor='w', padx=12, pady=(0, 4))
        row = ctk.CTkFrame(card, fg_color='transparent')
        row.pack(fill='x', padx=10)
        self.driver_load_choices = []
        for index in range(5):
            row.grid_columnconfigure(index, weight=1)
            ctk.CTkLabel(row, text=f'MD{index + 1}').grid(row=0, column=index)
            choice = ctk.CTkOptionMenu(row, values=list(LOAD_OPTIONS), width=84)
            choice.grid(row=1, column=index, padx=2, sticky='ew')
            self.driver_load_choices.append(choice)
        self.apply_mapping_button = ctk.CTkButton(card, text='Apply mapping', command=self.apply_custom_wiring)
        self.apply_mapping_button.pack(anchor='w', padx=12, pady=(8, 0))
        self.custom_wiring_status = ctk.CTkLabel(card, text='', wraplength=540, justify='left')
        self.custom_wiring_status.pack(anchor='w', padx=12, pady=(0, 6))

    def show_custom_wiring(self):
        if self.mag.layout != CUSTOM_LAYOUT:
            self.custom_wiring_card.pack_forget()
            return
        self.custom_wiring_card.pack(before=self.direction_guide_card, fill='x', padx=8, pady=8)
        loads = self.mag.driver_loads
        for choice, load in zip(self.driver_load_choices, loads or ('Select',) * 5):
            choice.set(load)
        self.custom_wiring_status.configure(text='Mapping saved.' if loads else 'Select a load for each driver.')
        self.update_wiring_controls()

    def update_wiring_controls(self):
        state = 'disabled' if self.mag.is_connected() else 'normal'
        for widget in (*self.driver_load_choices, self.apply_mapping_button):
            widget.configure(state=state)

    def toggle_connection(self):
        if self.mag.layout == CUSTOM_LAYOUT and not self.mag.is_connected():
            choices = tuple(choice.get() for choice in self.driver_load_choices)
            if choices != self.mag.driver_loads:
                message = 'Apply the driver assignments in Calibration before connecting.'
                self.mag.last_notice = message
                self.custom_wiring_status.configure(text=message)
                self.update_wiring_controls()
                return
        super().toggle_connection()
        self.update_wiring_controls()

    def apply_custom_wiring(self):
        try:
            if self.mag.layout != CUSTOM_LAYOUT or self.mag.is_connected() or self.capture or self.sequence:
                raise ValueError('Disconnect the Teensy before changing the custom mapping.')
            loads = validate_driver_loads([choice.get() for choice in self.driver_load_choices])
            if loads == self.mag.driver_loads:
                self.custom_wiring_status.configure(text='This mapping is already applied.')
                return
            path = self.custom_wiring_path()
            path.parent.mkdir(parents=True, exist_ok=True)
            temporary = None
            try:
                with NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent, delete=False) as temp:
                    temporary = Path(temp.name)
                    json.dump(loads, temp)
                temporary.replace(path)
            finally:
                if temporary is not None:
                    temporary.unlink(missing_ok=True)
            self.mag.set_custom_driver_loads(loads)
            self.direction_results.clear()
            for entry, limit, slope in zip(self.limit_entries, self.coil_wiring.default_limits, self.slope_entries):
                self.set_entry(entry, str(limit))
                self.set_entry(slope, '')
            self.refresh_coil_wiring()
            self.refresh_helm_summary()
            self.update_basic_calibrated_limit()
            preset = self.preset_state()
            if preset:
                self.restore_calibration({**self.snapshot_calibration(), **preset,
                                          'applied_signs': preset['profile'].sensor_signs})
                self.refresh_helm_summary()
                self.update_basic_calibrated_limit()
            message = self.calibration_notice()
            self.mag.last_notice = message
            self.custom_wiring_status.configure(text=message)
            self.coil_status.configure(text=message)
            self.sequence_status.configure(text='Choose a results folder to calibrate the new mapping.')
            self.direction_status.configure(text='Test the new wiring before calibration.')
        except (ValueError, OSError) as exc:
            self.custom_wiring_status.configure(text=str(exc))

    def setup_helm_basic_summary(self):
        self.helm_basic_summary = ctk.CTkFrame(self.basic_main, fg_color='#e7f1ea')
        self.helm_wiring_summary = ctk.CTkLabel(self.helm_basic_summary, text='', justify='left')
        self.helm_wiring_summary.pack(anchor='w', padx=16, pady=(10, 4))
        self.helm_profile_summary = ctk.CTkLabel(self.helm_basic_summary, text='', justify='left')
        self.helm_profile_summary.pack(anchor='w', padx=16, pady=4)
        ctk.CTkButton(self.helm_basic_summary, text='Open Helmholtz calibration',
            command=lambda: self.tabview.set('Calibration')).pack(anchor='w', padx=16, pady=(4, 12))
        self.setup_axial_wave_controls()

    def snapshot_mode(self):
        names = ('entry_hz', 'entry_amp', 'entry_v1', 'entry_v2', 'entry_v3',
                 'entry_kb_hz', 'entry_kb_amp', 'cal_xP', 'cal_xM', 'cal_yP', 'cal_yM', 'cal_z')
        return dict(entries={name: getattr(self, name).get() for name in names},
            waveform=self.wave_mode.get(), coordinates=self.coord_var.get(),
            dynamic_profile=self.mag.get_dynamic_calibration_profile(),
            dynamic_status=self.lbl_dynamic_profile.cget('text'),
            ds={name: getattr(self.dualsense, name) for name in
                ('amp', 'freq', 'max_freq', 'mode', 'vector', 'theta_deg', 'rotation_sign')})

    def restore_mode(self, state):
        self.coord_var.set(state['coordinates'])
        # This updates coordinate labels; saved components are restored afterward.
        self.update_coord_labels()
        for name, value in state['entries'].items():
            self.set_entry(getattr(self, name), value)
        self.wave_mode.set(state['waveform'])
        for name, value in state['ds'].items():
            setattr(self.dualsense, name, value)
        self.dualsense.last_left_xy = self.dualsense.vector[:2]
        self.dualsense.output_on = False
        self.dualsense.last_command = None
        self.dualsense.prev_buttons.clear()
        self.dualsense.button_press_times.clear()
        if self.mag.layout == 'legacy':
            self.mag._dynamic_calibration_profile = state['dynamic_profile']
            self.lbl_dynamic_profile.configure(text=state['dynamic_status'])
            self.update_dynamic_calibration_plot()
        self.on_basic_mode_change()
        self.remember_keyboard_values()
        self.refresh_keyboard_help()
        self.dualsense.on_layout_selected()
        self.update_dual_sense_display()

    def snapshot_calibration(self):
        return dict(profile=self.mag.helm_profile, slopes=[e.get() for e in self.slope_entries],
                    limits=[e.get() for e in self.limit_entries], signs=[e.get() for e in self.sign_choices],
                    axes=[e.get() for e in self.sensor_axis_choices], sensor_axes=self.mag.sensor_axes.copy(),
                    applied_signs=[self.mag.axis_sign_x, self.mag.axis_sign_y, self.mag.axis_sign_z],
                    results=self.direction_results.copy(), sweep=self.sequence_peak.get(),
                    suite=self.sequence_suite.get(), quick_amps=self.test_amps.get(),
                    direction_amps=self.direction_amps.get(),
                    driving=self.dualsense.driving_settings)

    def preset_state(self):
        profile = self.presets[self.mag.layout]
        if profile.driver_loads != self.mag.driver_loads:
            return {}
        return dict(profile=profile, slopes=list(map(str, profile.slopes)),
                    limits=list(map(str, profile.limits)), signs=list(map(str, profile.sensor_signs)),
                    axes=[axis.upper() for axis in profile.sensor_axes], sensor_axes=profile.sensor_axes)

    def restore_calibration(self, state):
        self.mag.helm_profile = state.get('profile')
        self.mag.sensor_axes = state.get('sensor_axes', list('yzx')).copy()
        signs = state.get('signs', ['1', '-1', '-1'])
        self.mag.set_axis_signs(*state.get('applied_signs', list(map(int, signs))))
        for choices, values in ((self.sign_choices, signs),
                                (self.sensor_axis_choices, state.get('axes', list('YZX')))):
            for choice, value in zip(choices, values):
                choice.set(value)
        for entries, values in ((self.slope_entries, state.get('slopes', [''] * 5)),
                                (self.limit_entries, state.get('limits', map(str, self.coil_wiring.default_limits)))):
            for entry, value in zip(entries, values):
                self.set_entry(entry, value)
        self.set_entry(self.sequence_peak, state.get('sweep', '1.0'))
        self.sequence_suite.set(state.get('suite', self.sequence_suite.cget('values')[0]))
        self.set_entry(self.test_amps, state.get('quick_amps', '0.5'))
        self.set_entry(self.direction_amps, state.get('direction_amps', '0.5'))
        self.direction_results = state.get('results', {}).copy()
        self.dualsense.driving_settings = state.get('driving', DrivingSettings())
        if hasattr(self, 'driving_entries'):
            for name, (entry, scale) in self.driving_entries.items():
                self.set_entry(entry, f'{getattr(self.dualsense.driving_settings, name) * scale:g}')
        self.coil_status.configure(text='Review the applied profile or calibrate for this wiring.')
        self.sequence_status.configure(text='Choose a results folder to run calibration. Drivers end OFF.')
        self.direction_status.configure(text='Choose the expected direction using the physical coil-frame arrows.')
        self.refresh_coil_wiring()

    def select_layout(self, selection):
        target = next((mode for mode, label in MODE_LABELS.items() if selection == label), None)
        if target is None:
            return
        if self.mag.is_connected() or self.capture or self.sequence:
            self.layout_choice.set(MODE_LABELS[self.active_mode])
            self.mag.last_notice = 'Disconnect before switching systems. Output and wiring belong to the selected system.'
            return
        if target == self.active_mode and target in self.mode_states:
            return
        self.mode_states[self.active_mode] = self.snapshot_mode()
        if self.active_mode in COIL_LAYOUTS:
            self.mode_states[self.active_mode]['calibration'] = self.snapshot_calibration()
        # No motion or held keyboard/controller input carries between systems.
        self.keyboard_control.stop()
        self.keyboard_adjust_active.clear()
        self.clear_all_key_highlights()
        self.dualsense.stop()
        self.mag.layout = target
        self.mag.layout_ready = False
        self.mag.clear_dynamic_calibration_profile()
        self.set_driver_ui_state(False)
        self.basic_field_command_mode = None
        DUALSENSE_SETTINGS.update(LEGACY_DS_SETTINGS)
        if target in COIL_LAYOUTS:
            DUALSENSE_SETTINGS.update(default_max_freq_hz=1.0, max_max_freq_hz=HELMHOLTZ_MAX_HZ,
                default_amp_mt=1.0, max_freq_click_step_hz=.1, max_freq_hold_rate_hz_per_s=.4,
                max_freq_hold_rate_max_hz_per_s=2.0, frequency_snap_to_zero_fraction=.02,
                frequency_snap_to_zero_min_hz=.01)
            if target not in self.mode_states:
                state = self.snapshot_mode()
                state['entries'].update(entry_hz='1.0', entry_amp='1.0', entry_kb_hz='0.25',
                    entry_kb_amp='1.0', entry_v1='1', entry_v2='0', entry_v3='0')
                state.update(waveform='Unidirectional', coordinates='Cartesian')
                state['ds'].update(amp=1.0, freq=0.0, max_freq=1.0, mode='unidirectional',
                    vector=(1.0, 0.0, 0.0), theta_deg=0.0, rotation_sign=1)
                self.mode_states[target] = state
            self.restore_calibration(self.mode_states[target].get('calibration', self.preset_state()))
            self.mode_description.configure(text='Static, rotating and single-axis fields', text_color='#1a5c28')
            self.mode_description.grid_configure(columnspan=1)
            self.coil_diagnostics_button.grid()
            self.mag.last_notice = self.calibration_notice()
            self.coil_status.configure(text=self.mag.last_notice)
            for widget in self.legacy_calibration_widgets:
                widget.grid_remove()
            self.helm_calibration_frame.grid(row=0, column=0, rowspan=2, sticky='nsew', padx=8, pady=(6,8))
            self.helm_calibration_footer.grid(row=2,column=0,sticky='ew',padx=8,pady=(0,8))
            self.cal_frame.grid_remove()
            self.helm_basic_summary.grid(row=1, column=0, sticky='ew', padx=10, pady=10)
            self.lbl_kb_info.configure(text=f'W A S D Z X toggle rotation. SPACE stops. T/Y: mT, O/P: 0.1 Hz steps (max {HELMHOLTZ_MAX_HZ:g} Hz).')
            self.lbl_ds_instructions.configure(text=self.driving_instructions())
        else:
            self.mag.helm_profile = None
            self.mag.set_axis_signs(1, -1, -1)
            self.mode_description.configure(text='Microscope Mount | Original actuation, high-frequency rotation and dynamic compensation', text_color='#245a93')
            self.coil_diagnostics_button.grid_remove()
            self.mode_description.grid_configure(columnspan=2)
            self.mag.last_notice = 'Microscope Mount selected. Original calibration, frequency range and controller behavior restored.'
            self.helm_calibration_frame.grid_remove()
            self.helm_calibration_footer.grid_remove()
            for widget in self.legacy_calibration_widgets:
                widget.grid()
            self.helm_basic_summary.grid_remove()
            self.cal_frame.grid()
            self.lbl_kb_info.configure(text=self.legacy_keyboard_hint)
            self.lbl_ds_instructions.configure(text=self.legacy_ds_instructions)
        self.active_mode = target
        self.show_custom_wiring()
        self.layout_choice.set(MODE_LABELS[target])
        self.title('Magnetic Control System | ' + MODE_LABELS[target])
        waveforms = ['Unidirectional', 'Sinusoid', 'Square']
        if target in COIL_LAYOUTS:
            waveforms.extend(AXIAL_WAVE_MODES)
        self.wave_type.configure(values=waveforms)
        self.restore_mode(self.mode_states[target])
        self.on_basic_mode_change()
        if target == 'legacy' and self.mag.get_dynamic_calibration_profile() is None and not getattr(self, '_legacy_profile_initialized', False):
            self.load_default_dynamic_calibration_profile()
            self._legacy_profile_initialized = True
        self.refresh_helm_summary()
        if hasattr(self,'driving_settings_card'):
            if target in COIL_LAYOUTS:self.driving_settings_card.grid()
            else:self.driving_settings_card.grid_remove()

    @staticmethod
    def driving_instructions():
        return ('R2: Accelerate | L2: Brake; release and press again to reverse\n'
            'Left stick left/right: Gradual steering; center holds heading\n'
            'Right stick up/down: Slow elevation adjustment | R3: Gradually level\n'
            f'L1 / R1: Lower / raise speed limit (0.1-{HELMHOLTZ_MAX_HZ:g} Hz) | Hold L3: Precision control\n'
            'D-pad up/down: Field strength | Square: Controlled stop\n'
            'X: Field output ON/OFF | Circle: Immediate stop + Drivers OFF\n'
            'Triangle: Static / driving, while stopped (output turns OFF)\n'
            'Static mode: R2 / L2 increase / decrease field strength. Re-enable drivers in the sidebar after Circle.')

    def setup_driving_settings(self):
        import customtkinter as ctk
        self.driving_settings_card=ctk.CTkFrame(self.ds_main,fg_color='#ffffff',border_width=1,border_color='#dce5ed')
        self.driving_settings_card.grid(row=3,column=0,sticky='ew',padx=8,pady=(0,12))
        self.driving_settings_card.grid_columnconfigure((1,3),weight=1)
        ctk.CTkLabel(self.driving_settings_card,text='Driving feel / Helmholtz',font=('Segoe UI',16,'bold')).grid(row=0,column=0,columnspan=4,sticky='w',padx=16,pady=(10,6))
        fields=[('deadzone','Stick deadzone / %',100),('steering_deg_s','Steering / deg per s',1),
            ('tilt_deg_s','Elevation / deg per s',1),('smoothing_s','Stick smoothing / s',1),
            ('acceleration_s','0 to maximum / s',1),('braking_s','Maximum to stop / s',1),('coast_s','Coast to stop / s',1)]
        self.driving_entries={}
        cfg=self.dualsense.driving_settings
        for i,(name,label,scale) in enumerate(fields):
            row,col=1+i//2,2*(i%2)
            ctk.CTkLabel(self.driving_settings_card,text=label,font=('Segoe UI',12)).grid(row=row,column=col,sticky='w',padx=(16,8),pady=5)
            entry=ctk.CTkEntry(self.driving_settings_card,width=80,height=32)
            entry.insert(0,f'{getattr(cfg,name)*scale:g}')
            entry.grid(row=row,column=col+1,sticky='ew',padx=(0,16),pady=5)
            self.driving_entries[name]=(entry,scale)
        ctk.CTkButton(self.driving_settings_card,text='Apply driving settings',command=self.apply_driving_settings).grid(row=5,column=0,columnspan=2,sticky='ew',padx=16,pady=8)
        ctk.CTkButton(self.driving_settings_card,text='Restore driving defaults',command=self.reset_driving_settings,fg_color='#64748b').grid(row=5,column=2,columnspan=2,sticky='ew',padx=16,pady=8)
        self.driving_status=ctk.CTkLabel(self.driving_settings_card,text='15% activation / 10% release deadzone. Settings apply to this session.',wraplength=600,justify='left',font=('Segoe UI',11),text_color='#64748b')
        self.driving_status.grid(row=6,column=0,columnspan=4,sticky='ew',padx=16,pady=(0,10))
        if self.mag.layout not in COIL_LAYOUTS:self.driving_settings_card.grid_remove()

    def apply_driving_settings(self):
        try:
            if self.dualsense.output_on:raise ValueError('Turn controller output OFF before changing driving settings.')
            settings=DrivingSettings(**{name:float(entry.get())/scale for name,(entry,scale) in self.driving_entries.items()}).validate()
            self.dualsense.driving_settings=settings
            self.dualsense.left_filter.reset();self.dualsense.right_filter.reset()
            self.dualsense.steering_rate=self.dualsense.tilt_rate=0
            self.dualsense.control_message=f'Applied: {settings.deadzone*100:g}% activation / {max(.02,settings.deadzone-.05)*100:g}% release.'
            self.driving_status.configure(text=self.dualsense.control_message)
        except (ValueError,TypeError) as exc:
            self.dualsense.control_message=str(exc)
            self.driving_status.configure(text=str(exc))

    def reset_driving_settings(self):
        settings=DrivingSettings()
        for name,(entry,scale) in self.driving_entries.items():self.set_entry(entry,f'{getattr(settings,name)*scale:g}')
        self.apply_driving_settings()

    def poll_dual_sense(self):
        super().poll_dual_sense()
        if self.mag.layout in COIL_LAYOUTS and self.drivers_enabled != self.mag.are_drivers_enabled():
            self.set_driver_ui_state(self.mag.are_drivers_enabled())

    def update_dual_sense_display(self):
        super().update_dual_sense_display()
        if self.mag.layout in COIL_LAYOUTS and hasattr(self.dualsense,'output_amp'):
            ds=self.dualsense
            self.lbl_ds_mode.configure(text='Mode: Static field' if ds.mode=='unidirectional' else 'Mode: Gradual driving')
            self.lbl_ds_values.configure(text=f'Field: {ds.output_amp:.2f} / {ds.amp:.2f} mT target | Frequency: {ds.freq:+.2f} Hz | Limit: {ds.max_freq:.1f} Hz')
            self.lbl_ds_rotation.configure(text=f'Heading: {ds.heading_deg:.1f} deg | '+('Precision ON' if ds.precision else 'Normal sensitivity'))
            if hasattr(self,'driving_status'):self.driving_status.configure(text=ds.control_message)

    def calibration_notice(self):
        if self.mag.helm_profile is self.presets[self.mag.layout]:
            name = 'X-biased' if self.mag.layout == CUSTOM_LAYOUT else 'Helmholtz'
            return f'{name} preset loaded · December 17, 2026 · Drivers OFF'
        if self.mag.helm_profile:
            return 'Measured profile active. Drivers OFF.'
        return 'Calibrate or load a profile matching the selected wiring.'

    def refresh_helm_summary(self):
        if self.mag.layout in COIL_LAYOUTS:
            if self.mag.layout == CUSTOM_LAYOUT and self.mag.driver_loads is None:
                text = 'Assign drivers in Calibration → Custom driver mapping'
            else:
                labels = self.coil_wiring.labels
                text = '  |  '.join(labels[:3]) + '\n' + '  |  '.join(labels[3:])
            self.helm_wiring_summary.configure(text=text)
        profile = self.mag.helm_profile
        if profile:
            limits = profile.axis_limits()
            model = 'Field correction active' if profile.response_mT_per_A is not None else 'Applied calibration'
            text = model + ' | Axis limits: ' + ', '.join(f'{a.upper()} {v:.3g} mT' for a, v in limits.items())
        else:
            text = 'Calibration required: measure or load the new coils in the Calibration tab.'
        self.helm_profile_summary.configure(text=text)

    def sensor_sign_changed(self, _selection):
        self.abort_capture('Sensor mapping changed: run step 2 to recalibrate all five drivers.')
        self.mag.set_axis_signs(*[int(e.get()) for e in self.sign_choices])
        try:
            self.mag.sensor_axes = self.selected_sensor_axes()
        except ValueError as exc:
            self.coil_status.configure(text=str(exc))
        self.direction_results.clear()
        self.refresh_direction_history()
        self.mag.helm_profile = None
        self.refresh_helm_summary()
        for entry in self.slope_entries:
            self.set_entry(entry, '')
        self.update_basic_calibrated_limit()

    def read_profile(self):
        if self.mag.layout == CUSTOM_LAYOUT and self.mag.driver_loads is None:
            raise ValueError('Apply the custom driver mapping before creating a profile.')
        profile = HelmholtzProfile([e.get() for e in self.slope_entries],
            [e.get() for e in self.limit_entries], [int(e.get()) for e in self.sign_choices], self.selected_sensor_axes(),
            layout=self.mag.layout, driver_loads=self.mag.driver_loads)
        active = self.mag.helm_profile
        if active and active.response_mT_per_A is not None and (
                profile.slopes, profile.sensor_signs, profile.sensor_axes) == (
                active.slopes, active.sensor_signs, active.sensor_axes):
            if profile.limits == active.limits:
                return active
            if any(limit > measured for limit, measured in zip(profile.limits, active.limits)):
                raise ValueError('Rerun calibration before increasing the tested driver limits.')
            return HelmholtzProfile(profile.slopes, profile.limits, profile.sensor_signs, profile.sensor_axes,
                                    active.response_mT_per_A, active.enabled_bias_mT, layout=profile.layout, driver_loads=profile.driver_loads)
        return profile

    def apply_entries(self, profile=None):
        try:
            if self.capture or self.sequence:
                raise ValueError('Finish or stop calibration first.')
            if self.mag.layout not in COIL_LAYOUTS:
                raise ValueError('Select Helmholtz first.')
            if profile is None:
                profile = self.read_profile()
            self.mag.apply_profile(profile)
            self.set_driver_ui_state(False)
            self.dualsense.output_on = False
            self.dualsense.last_command = None
            self.update_basic_calibrated_limit()
            self.coil_status.configure(text='Profile applied. Axis limits (mT): ' + str(profile.axis_limits()))
            self.refresh_helm_summary()
        except Exception as exc:
            self.coil_status.configure(text=str(exc))

    def save_profile(self):
        try:
            profile = self.read_profile()
            path = filedialog.asksaveasfilename(defaultextension='.json', filetypes=[('Helmholtz profile', '*.json')])
            if path:
                profile.save(path)
                self.coil_status.configure(text='Saved ' + path)
        except Exception as exc:
            self.coil_status.configure(text=str(exc))

    def load_profile(self):
        path = filedialog.askopenfilename(filetypes=[('Helmholtz profile', '*.json')])
        if not path:
            return
        try:
            if self.capture or self.sequence:
                raise ValueError('Stop measurement before loading a profile.')
            profile = HelmholtzProfile.load(path)
            self.mag.check_profile_wiring(profile)
            # Loading and applying are one action; apply_profile stops and disables output.
            for entry, value in zip(self.slope_entries, profile.slopes):
                self.set_entry(entry, str(value))
            for entry, value in zip(self.limit_entries, profile.limits):
                self.set_entry(entry, str(value))
            for entry, value in zip(self.sign_choices, profile.sensor_signs):
                entry.set(str(value))
            for entry, value in zip(self.sensor_axis_choices, profile.sensor_axes):
                entry.set(value.upper())
            self.apply_entries(profile)
        except Exception as exc:
            self.coil_status.configure(text=str(exc))

    def start_capture(self, index):
        try:
            if self.capture or self.sequence:
                raise ValueError('Another measurement is running.')
            if self.mag.layout not in COIL_LAYOUTS or not self.mag.is_connected() or not self.mag.layout_ready:
                raise ValueError('Select Helmholtz and connect to the existing firmware first.')
            self.mag.require_tmag()
            amps = float(self.test_amps.get())
            limit = float(self.limit_entries[index].get())
            if not math.isfinite(amps) or not math.isfinite(limit) or not .05 <= amps <= min(1, limit):
                raise ValueError('Test current must be 0.05-1 A and within the driver limit.')
            self.dualsense.output_on = False
            self.dualsense.last_command = None
            self.keyboard_control.stop()
            self.mag.stop()
            self.mag.drivers_off()
            self.mag.sensor_axes = self.selected_sensor_axes()
            self.mag.set_axis_signs(*[int(e.get()) for e in self.sign_choices])
            self.mag.calibration_active = True
            self.capture = dict(index=index, amps=amps, stage=0, means=[], samples=[],
                                stop_generation=self.mag.stop_generation, off_generation=self.mag.driver_off_generation)
            self.capture_generation += 1
            self.capture_phase(self.capture_generation)
        except Exception as exc:
            if self.capture or self.sequence:
                self.abort_capture(str(exc))
            else:
                self.coil_status.configure(text=str(exc))

    def capture_phase(self, generation):
        if not self.capture or generation != self.capture_generation:
            return
        try:
            c = self.capture
            amps = c['amps'] * (-1 if c['stage'] == 0 else 1)
            # Command the neutralized current output BEFORE enabling the drivers.
            if self.mag.stop_generation != c['stop_generation'] or self.mag.driver_off_generation != c['off_generation']:
                raise ValueError('Measurement aborted by STOP.')
            self.mag.single_coil_amps(CHANNELS[c['index']], amps)
            if not self.mag.drivers_on():
                raise ValueError('Drivers did not acknowledge ON.')
            self.set_driver_ui_state(True)
            c.update(start=time.monotonic(), samples=[], timestamp=None)
            self.coil_status.configure(text=f"Measuring {self.coil_wiring.labels[c['index']]} at {amps:+g} DRIVER A...")
            self.after(50, lambda: self.capture_tick(generation))
        except Exception as exc:
            self.abort_capture(str(exc))

    def capture_tick(self, generation):
        if not self.capture or generation != self.capture_generation:
            return
        try:
            c = self.capture
            if not self.mag.is_connected() or not self.mag.are_drivers_enabled() or self.mag.stop_generation != c['stop_generation'] or self.mag.driver_off_generation != c['off_generation']:
                raise ValueError('Measurement aborted by stop, disable, or disconnect.')
            elapsed = time.monotonic() - c['start']
            sample = self.mag.get_latest_coil_field()
            timestamp = sample['timestamp_us']
            if .6 <= elapsed <= 1.4 and timestamp != c['timestamp']:
                c['samples'].append(tuple(sample[a + '_mT'] for a in ('bx', 'by', 'bz')))
            c['timestamp'] = timestamp
            if elapsed < 1.4:
                self.after(50, lambda: self.capture_tick(generation))
                return
            if len(c['samples']) < 8:
                raise ValueError('Insufficient fresh TMAG samples. Check sensor and stream.')
            c['means'].append(tuple(statistics.mean(s[i] for s in c['samples']) for i in range(3)))
            # Internal neutralization does not count as a user STOP.
            self.mag._send('stop')
            self.mag.drivers_off()
            c['off_generation'] = self.mag.driver_off_generation
            self.set_driver_ui_state(False)
            if c['stage'] == 0:
                c['stage'] = 1
                self.after(400, lambda: self.capture_phase(generation))
                return
            slopes = [(hi - lo) / (2 * c['amps']) for lo, hi in zip(*c['means'])]
            axis = ('x', 'y', 'z').index(self.coil_wiring.axes[c['index']])
            slope = slopes[axis]
            if not math.isfinite(slope) or abs(slope) < .001:
                raise ValueError('Field response too small. Check wiring / TMAG orientation.')
            if max(abs(v) for i, v in enumerate(slopes) if i != axis) > .25 * abs(slope):
                raise ValueError('Large off-axis response. Check sensor orientation before calibrating.')
            self.set_entry(self.slope_entries[c['index']], f'{slope:.7g}')
            self.abort_capture(f'Measured {self.coil_wiring.labels[c["index"]]}: {slope:+.6g} mT/driver A. '
                               'Measure all drivers, then Apply. Validate at additional currents.')
        except Exception as exc:
            self.abort_capture(str(exc))

    def abort_capture(self, message='Calibration / field stopped. Drivers OFF.'):
        if self.sequence:
            self.sequence.cancel()
            self.sequence_status.configure(text='Stopping automatic sequence; outputs are being disabled...')
            return
        was_direction = self.capture and self.capture.get('kind') == 'direction'
        self.capture_generation += 1
        self.capture = None
        if was_direction:
            self.direction_status.configure(text=message)
        for control in self.sequence_controls:
            control.configure(state='normal')
        self.mag.calibration_active = False
        self.mag.stop()
        if self.mag.is_connected():
            self.mag.drivers_off()
        self.set_driver_ui_state(False)
        self.coil_status.configure(text=message)

    def send_basic_command(self):
        if self.is_axial_wave():
            self.run_axial_wave()
            return
        if self.mag.layout in COIL_LAYOUTS and self.wave_mode.get() != 'Unidirectional':
            try:
                hz = float(self.entry_hz.get())
                if not math.isfinite(hz):
                    raise ValueError('Frequency must be finite.')
                self.set_entry(self.entry_hz, str(max(-HELMHOLTZ_MAX_HZ, min(HELMHOLTZ_MAX_HZ, hz))))
            except ValueError as exc:
                self.lbl_basic_status.configure(text=str(exc), text_color='red')
                return
        super().send_basic_command()

    def motor_drivers_off(self):
        super().motor_drivers_off()
        if self.basic_field_command_mode in AXIAL_WAVE_MODES and not self.mag.are_drivers_enabled():
            self.basic_field_command_mode = None
            self.lbl_basic_status.configure(text='Axial waveform stopped. Apply field to restart.', text_color='gray')

    def apply_keyboard_adjustment(self, key, initial_press=False, dt=0.0, held_s=0.0):
        if not self.commit_keyboard_values():return
        if self.mag.layout not in COIL_LAYOUTS or key not in ('o', 'p'):
            return super().apply_keyboard_adjustment(key, initial_press, dt, held_s)
        value = float(self.entry_kb_hz.get())  # Already validated above.
        if not initial_press and held_s < 1.0:
            return
        delta = .1 if initial_press else dt * (.5 if held_s < 5 else 1.0)
        value = max(0, min(HELMHOLTZ_MAX_HZ, value + delta * (1 if key == 'o' else -1)))
        self.set_entry(self.entry_kb_hz, f'{value:.2f}')
        if self.keyboard_control.active_key:
            result = self.keyboard_control.send_command(self.keyboard_control.active_key,
                self.entry_kb_amp.get(), self.entry_kb_hz.get())
            self.apply_keyboard_result(result)

    def poll_layout_notice(self):
        self.layout_notice.configure(text=self.mag.last_notice)
        self.after(150, self.poll_layout_notice)

    def on_close(self):
        if self.sequence:
            self.sequence.cancel()
            self.after(100, self.finish_close_after_sequence)
            return
        if self.capture:
            self.abort_capture()
        super().on_close()


def verify_packaged_modes(app, report_path):
    """Offline build check: exercise all three GUI modes, without connecting."""
    import json
    from pathlib import Path
    report = {'passed': False, 'modes': {}}
    try:
        for label in MODE_LABELS.values():
            app.select_layout(label)
            if app.mag.layout in COIL_LAYOUTS:
                preset = app.presets[app.mag.layout]
                if preset.driver_loads == app.mag.driver_loads:
                    assert app.mag.helm_profile == preset
                    assert app.read_profile() == preset
                    assert app.mag.sensor_axes == preset.sensor_axes
                    assert not app.mag.are_drivers_enabled()
                else:
                    assert app.mag.helm_profile is None
            names = sorted(app.tabview._name_list, key=app.tabview.index)
            assert names == ['Basic', 'Calibration', 'Keyboard', 'DualSense', 'Magnetic Field Measurements']
            for tab in names:
                app.tabview.set(tab)
                app.update_idletasks()
            report['modes'][app.mag.layout] = dict(tabs=names,
                preset_limits=app.mag.helm_profile.limits if app.mag.helm_profile else None,
                frequency_ceiling=DUALSENSE_SETTINGS['max_max_freq_hz'],
                dynamic_profile=app.mag.get_dynamic_calibration_profile() is not None,
                controller_output=app.dualsense.output_on)
        assert all(name in app.direction_history.cget('text') for name in app.coil_wiring.labels)
        assert app.direction_current_unit.cget('text') == 'Driver A'
        assert app.custom_wiring_card.winfo_manager() == 'pack'
        assert len(app.driver_load_choices) == 5
        app.select_layout(MODE_LABELS['helmholtz'])
        assert app.sequence_start.cget('text') == 'Calibrate all five drivers'
        for mode in AXIAL_WAVE_MODES:
            assert mode in app.wave_type.cget('values')
            app.tabview.set('Basic')
            app.wave_type.set(mode)
            app.on_basic_mode_change()
            assert app.field_axis.cget('values') == ['X', 'Y', 'Z']
            assert app.axial_wave_row.winfo_manager() == 'grid'
        report['axial_wave_modes_available'] = True
        assert app.direction_start.cget('text') == 'Test selected coil / pair'
        app.open_coil_diagnostics()
        assert app.tabview.get() == 'Calibration'
        assert app.coil_diagnostics_button.winfo_manager() == 'grid'
        assert all(name in app.direction_history.cget('text') for name in app.coil_wiring.labels)
        assert app.direction_current_unit.cget('text') == 'A per X coil'
        report['x_coil_current_unit_available'] = True
        report['coil_diagnostics_shortcut_available'] = True
        assert app.lbl_driver_status.cget('text') == 'DISCONNECTED'
        assert app.lbl_field_output.cget('text') == 'OUTPUT OFF'
        assert app.record_switch.get() == 0
        assert not app.mag.is_logging()
        report['live_field_sidebar_available'] = True
        report['axis_square_and_direction_guide_available'] = True
        report['automatic_sequence_available'] = True
        assert app.driving_settings_card.winfo_manager() == 'grid'
        report['smooth_driving_controls_available'] = True
        assert app.tabview.cget('command') == app.keyboard_tab_changed
        assert app.entry_kb_hz._entry.cget('validate') == 'key'
        report['keyboard_focus_handling_available'] = True
        assert report['modes']['legacy']['dynamic_profile']
        for layout in COIL_LAYOUTS:
            assert report['modes'][layout]['frequency_ceiling'] == HELMHOLTZ_MAX_HZ
            assert not report['modes'][layout]['dynamic_profile']
        assert not any(m['controller_output'] for m in report['modes'].values())
        report['passed'] = True
    except Exception as exc:
        report['error'] = repr(exc)
    finally:
        Path(report_path).write_text(json.dumps(report, indent=2))
        for task in app.tk.call('after','info'):
            app.tk.call('after','cancel',task)
        app.destroy()


if __name__ == '__main__':
    import sys
    app = HelmholtzControlSystem()
    if len(sys.argv) == 3 and sys.argv[1] == '--verify-modes':
        app.after(1500, lambda: verify_packaged_modes(app, sys.argv[2]))
    app.mainloop()
