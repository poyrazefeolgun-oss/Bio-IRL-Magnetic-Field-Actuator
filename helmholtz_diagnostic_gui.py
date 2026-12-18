"""The supplementary diagnostic, labeled for the new physical driver layout."""
import os
import sys

if sys.stdout is None:
    sys.stdout = open(os.devnull, 'w')
if sys.stderr is None:
    sys.stderr = open(os.devnull, 'w')

import customtkinter as ctk

from coil_diagnostic_gui import CoilDiagnosticGUI
from helmholtz_backend import LayoutController
from helmholtz_profile import CHANNELS, DRIVER_CURRENT_CAP_A, LABELS


class DiagnosticController(LayoutController):
    def _acknowledge_enable_off(self):
        try:
            super()._acknowledge_enable_off()
        except TimeoutError:
            # OFF is idempotent. Allow one retry for a delayed startup acknowledgement.
            super()._acknowledge_enable_off()


class HelmholtzDiagnosticGUI(CoilDiagnosticGUI):
    controller_class = DiagnosticController
    coils = tuple(zip(CHANNELS, LABELS))
    current_range_text = f'Total driver current: ±{DRIVER_CURRENT_CAP_A:g} A per driver'
    pulse_duration_ms = 5000

    def __init__(self):
        self.pulse_timer = None
        super().__init__()
        self.title('Helmholtz Driver Current / TMAG Diagnostic')

    def _build_coil_card(self, parent):
        super()._build_coil_card(parent)
        self.pulse_switch = ctk.CTkSwitch(parent, text='5 s pulse', command=self.pulse_mode_changed)
        self.pulse_switch.select()
        self.pulse_switch.grid(row=6, column=0, padx=14, pady=(5, 3), sticky='e')

    def run_coil(self, channel):
        if super().run_coil(channel):
            self.start_pulse_timer()

    def drivers_on(self):
        was_enabled = self.mag.are_drivers_enabled()
        super().drivers_on()
        if not was_enabled:
            self.start_pulse_timer()

    def drivers_off(self):
        self.zero_coils()
        super().drivers_off()

    def zero_coils(self):
        self.cancel_pulse_timer()
        super().zero_coils()

    def toggle_connection(self):
        self.cancel_pulse_timer()
        super().toggle_connection()

    def pulse_mode_changed(self):
        if self.active_channel is not None:
            self.drivers_off()
        mode = '5 s pulse' if self.pulse_switch.get() else 'Continuous'
        self.lbl_command.configure(text=f'Mode: {mode}. Press Run to set the current.', text_color='#555555')

    def start_pulse_timer(self):
        self.cancel_pulse_timer()
        if (self.pulse_switch.get() and self.active_channel is not None
                and self.mag.is_connected() and self.mag.are_drivers_enabled()):
            self.pulse_timer = self.after(self.pulse_duration_ms, self.finish_pulse)

    def cancel_pulse_timer(self):
        if self.pulse_timer is not None:
            self.after_cancel(self.pulse_timer)
            self.pulse_timer = None

    def finish_pulse(self):
        self.pulse_timer = None
        if self.mag.is_connected():
            self.drivers_off()

    def on_close(self):
        self.cancel_pulse_timer()
        super().on_close()

if __name__ == '__main__':
    HelmholtzDiagnosticGUI().mainloop()
