"""Geometry checks for the screen-fit changes, with hardware disconnected."""
import unittest
import time
from helmholtz_gui import HelmholtzControlSystem

class LayoutTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app=HelmholtzControlSystem()
        cls.app.after_cancel(cls.app._startup_maximize)
        cls.app.state('normal')
        cls.app.update()
    @classmethod
    def tearDownClass(cls):
        for task in cls.app.tk.call('after','info'):cls.app.tk.call('after','cancel',task)
        cls.app.destroy()
    def fit(self,widget,container):
        self.assertGreaterEqual(widget.winfo_rootx(),container.winfo_rootx()-2)
        self.assertGreaterEqual(widget.winfo_rooty(),container.winfo_rooty()-2)
        self.assertLessEqual(widget.winfo_rootx()+widget.winfo_width(),container.winfo_rootx()+container.winfo_width()+2)
        self.assertLessEqual(widget.winfo_rooty()+widget.winfo_height(),container.winfo_rooty()+container.winfo_height()+2)
    def test_axis_square_and_direction_controls_fit_minimum_width(self):
        app=self.app
        app.geometry('1000x620'); app.select_layout('Helmholtz (0-50 Hz)')
        app.tabview.set('Basic'); app.wave_mode.set('Axis square'); app.on_basic_mode_change()
        deadline=time.monotonic()+.3
        while time.monotonic()<deadline: app.update(); time.sleep(.01)
        self.fit(app.field_axis,app.basic_main._parent_canvas)
        self.fit(app.btn_run,app.basic_main._parent_canvas)
        self.fit(app.coil_diagnostics_button,app.title_card)
        self.assertLessEqual(app.mode_description.winfo_rootx()+app.mode_description.winfo_width(),
                             app.coil_diagnostics_button.winfo_rootx())
        app.tabview.set('Calibration')
        deadline=time.monotonic()+.3
        while time.monotonic()<deadline: app.update(); time.sleep(.01)
        canvas=app.helm_calibration_frame._parent_canvas
        for widget in [app.direction_target,app.direction_start,*app.sign_choices,*app.sensor_axis_choices]:
            self.assertGreaterEqual(widget.winfo_rootx(),canvas.winfo_rootx()-2)
            self.assertLessEqual(widget.winfo_rootx()+widget.winfo_width(),canvas.winfo_rootx()+canvas.winfo_width()+2)
        app.wave_mode.set('Unidirectional'); app.on_basic_mode_change()
    def test_pages_and_stop_controls_fit_supported_window_sizes(self):
        app=self.app
        for width,height in ((1000,620),(1280,720),(1440,820)):
            app.geometry(f'{width}x{height}')
            for mode in ('Microscope Mount', 'Helmholtz (0-50 Hz)', 'Helmholtz Custom (0-50 Hz)'):
                app.select_layout(mode)
                for tab in ('Basic','Calibration','Keyboard','DualSense','Magnetic Field Measurements'):
                    with self.subTest(size=(width,height),mode=mode,tab=tab):
                        app.tabview.set(tab)
                        # CTkTabview.set schedules the previous tab's removal
                        # after 100 ms. Let that transition and layout settle
                        # before measuring or selecting another tab.
                        deadline=time.monotonic()+.25
                        while time.monotonic()<deadline:
                            app.update()
                            time.sleep(.01)
                        self.fit(app.global_stop_button,app)
                        self.fit(app.global_off_button,app)
                        self.fit(app.layout_choice,app.title_card)
                        if tab=='Keyboard':
                            for button in list(app.key_widgets.values())+[app.btn_kb_stop]:self.fit(button,app.kb_main._parent_canvas)
                        elif tab=='Basic':self.fit(app.btn_run,app.basic_main._parent_canvas)
                        elif tab=='Calibration' and mode.startswith('Helmholtz'):
                            self.fit(app.helm_calibration_footer,app.tab_dynamic)
                        elif tab=='DualSense':
                            self.fit(app.btn_ds_reset,app.ds_main._parent_canvas)
                            self.assertGreaterEqual(app.ds_status_card.winfo_width(),app.ds_main._parent_canvas.winfo_width()-40)
                        elif tab=='Magnetic Field Measurements':self.fit(app.btn_measure_stop,app.tab_measure)

if __name__=='__main__':unittest.main(verbosity=2)
