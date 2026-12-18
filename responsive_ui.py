"""Presentation-only layout for the existing actuator controls."""
import math
import time

import customtkinter as ctk
from GUI_Helper_DualSense_Lib import VisualizationManager
from helmholtz_profile import COIL_LAYOUTS, MODE_LABELS

BG='#f1f5f9'
CARD='#ffffff'
INK='#172b3a'
MUTED='#64748b'
LINE='#dce5ed'
ACCENT='#147d70'
RED='#c43e4a'


def install_theme():
    theme=ctk.ThemeManager.theme
    theme['CTk']['fg_color']=[BG,BG]
    theme['CTkFrame'].update(fg_color=[CARD,CARD], top_fg_color=[CARD,CARD], border_color=[LINE,LINE], corner_radius=12)
    theme['CTkLabel']['text_color']=[INK,INK]
    theme['CTkButton'].update(fg_color=[ACCENT,ACCENT],hover_color=['#10665c','#10665c'],corner_radius=8)
    theme['CTkEntry'].update(fg_color=[CARD,CARD],border_color=['#c7d3df','#c7d3df'],border_width=1,corner_radius=7,text_color=[INK,INK])
    theme['CTkOptionMenu'].update(fg_color=[ACCENT,ACCENT],button_color=['#10665c','#10665c'],corner_radius=7)
    theme['CTkSegmentedButton'].update(fg_color=['#e4ebf2','#e4ebf2'],selected_color=['#c9e8e0','#c9e8e0'],
        selected_hover_color=['#b7ded4','#b7ded4'],unselected_color=['#e4ebf2','#e4ebf2'],
        unselected_hover_color=['#d4e1e9','#d4e1e9'],text_color=[INK,INK])
    theme['CTkFont'].update(family='Segoe UI',size=13)


def card(parent, **kwargs):
    return ctk.CTkFrame(parent,fg_color=CARD,border_width=1,border_color=LINE,corner_radius=12,**kwargs)


DISPLAY_MAX_HZ = 50.0
COMMAND_COLOR = '#2563eb'
MEASURED_COLOR = '#168050'


class LiveFieldVisualization(VisualizationManager):
    def draw_field(self, command, amplitude, measured):
        size = (self.canvas_width, self.canvas_height)
        if getattr(self, '_reference_size', None) != size:
            self._reference_size = size
            self.canvas.delete('all')
            self.draw_sphere_reference()
            self.draw_axis_reference()
            self._arrows = {
                color: self.canvas.create_line(0, 0, 0, 0, fill=color, width=3, arrow='last', state='hidden')
                for color in (COMMAND_COLOR, MEASURED_COLOR)
            }

        scale = max(amplitude or self.measured_field_full_scale_mT, math.hypot(*(command or (0, 0, 0))))
        for color, vector in ((COMMAND_COLOR, command), (MEASURED_COLOR, measured)):
            arrow = self._arrows[color]
            magnitude = math.hypot(*vector) if vector is not None else 0
            if magnitude > 1e-6:
                endpoint = tuple(value / max(magnitude, scale) for value in vector)
                self.canvas.coords(arrow, *self.project(0, 0, 0), *self.project(*endpoint))
                self.canvas.itemconfigure(arrow, state='normal')
            else:
                self.canvas.itemconfigure(arrow, state='hidden')


class ResponsiveUIMixin:
    def setup_persistent_left_panel(self):
        self.left_panel_width=286
        self.canvas_width=self.canvas_height=230
        self.frame_left=card(self,width=286)
        self.frame_left.grid(row=0,column=0,sticky='nsew',padx=(12,8),pady=12)
        self.frame_left.grid_propagate(False)
        self.frame_left.grid_columnconfigure(0,weight=1)
        self.frame_left.grid_rowconfigure(0,weight=1)
        side=ctk.CTkScrollableFrame(self.frame_left,fg_color=CARD,width=252,corner_radius=0)
        side.grid(row=0,column=0,sticky='nsew',padx=6,pady=(8,0))
        self.sidebar = side
        self.visualization_square=ctk.CTkFrame(side,width=156,height=156,fg_color=CARD)
        self.visualization_square.pack(pady=(0, 2))
        self.visualization_square.pack_propagate(False)
        self.canvas=ctk.CTkCanvas(self.visualization_square,bg=CARD,highlightthickness=0)
        self.canvas.place(x=0,y=0,relwidth=1,relheight=1)
        self.visualization=LiveFieldVisualization(self.canvas,230,230)
        self.canvas.bind('<Configure>',lambda e:self.visualization.resize(e.width,e.height))
        legend = ctk.CTkFrame(side, fg_color='transparent')
        legend.pack(pady=(0, 5))
        ctk.CTkLabel(legend, text='Command', text_color=COMMAND_COLOR).pack(side='left', padx=6)
        ctk.CTkLabel(legend, text='TMAG', text_color=MEASURED_COLOR).pack(side='left', padx=6)
        output = card(side)
        output.pack(fill='x', padx=2, pady=(0, 8))
        ctk.CTkLabel(output, text='Field command', font=('Segoe UI', 12, 'bold')).pack(anchor='w', padx=10, pady=(4, 0))
        self.lbl_field_output = ctk.CTkLabel(output, text='OUTPUT OFF', font=('Segoe UI', 23, 'bold'))
        self.lbl_field_output.pack(anchor='w', padx=10)
        self.lbl_field_waveform = ctk.CTkLabel(output, text='', text_color=MUTED, wraplength=218)
        self.lbl_measured_output = ctk.CTkLabel(output, text='TMAG  ·  No live reading',
            font=('Segoe UI', 15, 'bold'), text_color=MEASURED_COLOR)
        self.lbl_measured_output.pack(anchor='w', padx=10, pady=(0, 5))
        self._last_field_command = None
        self._tmag_sample = (None, 0.0)

        connect=card(side)
        connect.pack(fill='x',padx=2,pady=(0,8))

        self.port_option=ctk.CTkOptionMenu(connect,values=self.hardware.get_ports(),width=220,height=32)
        self.port_option.pack(fill='x',padx=10,pady=(7, 1))
        row=ctk.CTkFrame(connect,fg_color='transparent');row.pack(fill='x',padx=10,pady=4)
        row.grid_columnconfigure(0,weight=1)
        self.btn_connect=ctk.CTkButton(row,text='Connect',command=self.toggle_connection,width=136,height=32)
        self.btn_connect.grid(row=0,column=0,sticky='ew',padx=(0,6))
        self.btn_refresh_ports=ctk.CTkButton(row,text='Refresh',command=self.refresh_ports,width=70,height=32,fg_color='#64748b')
        self.btn_refresh_ports.grid(row=0,column=1)
        self.lbl_status=ctk.CTkLabel(connect,text='Disconnected',text_color=MUTED,font=('Segoe UI',12))
        self.lbl_status.pack(anchor='w',padx=10,pady=(0,5))
        self.driver_card=card(side);self.driver_card.pack(fill='x',padx=2,pady=(0,4))
        ctk.CTkLabel(self.driver_card,text='Motor drivers',font=('Segoe UI',14,'bold')).pack(anchor='w',padx=10,pady=(7,0))
        self.lbl_driver_status = ctk.CTkLabel(self.driver_card, text='DISCONNECTED',
            font=('Segoe UI', 23, 'bold'), text_color=MUTED)
        self.lbl_driver_status.pack(anchor='w', padx=10)
        self.lbl_driver_error = ctk.CTkLabel(self.driver_card, text='', font=('Segoe UI', 11),
                                            text_color=RED, wraplength=218, justify='left')
        self._last_driver_status = None
        row=ctk.CTkFrame(self.driver_card,fg_color='transparent');row.pack(fill='x',padx=10,pady=(3,9))
        for i in (0,1): row.grid_columnconfigure(i,weight=1)
        self.btn_drivers_on=ctk.CTkButton(row,text='Drivers ON',command=self.motor_drivers_on,width=102,height=32)
        self.btn_drivers_on.grid(row=0,column=0,sticky='ew',padx=(0,4))
        self.btn_drivers_off=ctk.CTkButton(row,text='Drivers OFF',command=self.motor_drivers_off,width=102,height=32,fg_color=RED,hover_color='#a9313c')
        self.btn_drivers_off.grid(row=0,column=1,sticky='ew',padx=(4,0))
        self.live_field_card=card(side);self.live_field_card.pack(fill='x',padx=2,pady=(0,2))
        switches = ctk.CTkFrame(self.live_field_card, fg_color='transparent')
        switches.pack(fill='x', padx=9, pady=(7, 3))
        self.sensor_switch = ctk.CTkSwitch(switches, text='TMAG', width=120, command=self.toggle_tmag,
                                          progress_color=ACCENT, state='disabled')
        self.sensor_switch.pack(side='left')
        self._sensor_ui = None
        metrics=ctk.CTkFrame(self.live_field_card,fg_color='transparent');metrics.pack(fill='x',padx=8)
        self.axis_metrics=[]
        for i,(axis,color) in enumerate(zip('XYZ',('#c7544c','#198371','#5769ac'))):
            metrics.grid_columnconfigure(i,weight=1)
            ctk.CTkLabel(metrics,text=axis,text_color=color,font=('Segoe UI',12,'bold')).grid(row=0,column=i)
            label=ctk.CTkLabel(metrics,text='0.000',font=('Consolas',14,'bold'))
            label.grid(row=1,column=i,padx=2);self.axis_metrics.append(label)
        self.lbl_live_mag = ctk.CTkLabel(self.live_field_card, text='Waiting for TMAG',
            font=('Consolas', 11), text_color=MUTED)
        self.lbl_live_mag.pack(padx=6, pady=(3, 6))
        self.record_switch = ctk.CTkSwitch(switches, text='CSV', width=80,
                                           command=self.toggle_field_log, progress_color=ACCENT)
        self.record_switch.pack(side='right')
        self.lbl_log_status = ctk.CTkLabel(self.live_field_card, text='', font=('Segoe UI', 11),
                                          text_color=MUTED, wraplength=218, justify='left')
        footer=ctk.CTkFrame(self.frame_left,fg_color=CARD)
        footer.grid(row=1,column=0,sticky='ew',padx=12,pady=10)
        footer.grid_columnconfigure((0,1),weight=1)
        self.global_stop_button=ctk.CTkButton(footer,text='STOP FIELD',command=self.stop_all_output,width=118,height=38,fg_color=RED,hover_color='#a9313c')
        self.global_stop_button.grid(row=0,column=0,sticky='ew',padx=(0,4))
        self.global_off_button=ctk.CTkButton(footer,text='Drivers OFF',command=self.motor_drivers_off,width=118,height=38,fg_color='#334b60')
        self.global_off_button.grid(row=0,column=1,sticky='ew',padx=(4,0))
        for container in (legend, output, connect, self.driver_card, metrics, self.live_field_card):
            for child in container.winfo_children():
                if isinstance(child, ctk.CTkLabel):
                    child.configure(height=18)
        self.bind('<Configure>',self.resize_visualization,add='+')

    def resize_visualization(self,event):
        if event.widget is self:
            size = max(82, min(215, int(self._reverse_window_scaling(event.height)) - 640))
            if abs(self.visualization_square.cget('height')-size)>4:
                self.visualization_square.configure(width=size,height=size)

    def toggle_tmag(self):
        self.mag.set_tmag_enabled(bool(self.sensor_switch.get()))
        self._sensor_ui = None
        self.sync_tmag()
        self.sync_record_switch()

    def sync_tmag(self):
        enabled = self.mag.tmag_enabled
        state = (self.mag.is_connected(), enabled, self.mag.calibration_active)
        if state == self._sensor_ui:
            return
        self._sensor_ui = state
        if enabled:
            self.sensor_switch.select()
        else:
            self.sensor_switch.deselect()
            self._tmag_sample = (None, 0.0)
            self.lbl_log_status.pack_forget()
        self.sensor_switch.configure(text='Live TMAG',
            state='disabled' if self.mag.calibration_active else 'normal')
        self.record_switch.configure(state='normal' if enabled and self.mag.is_connected() else 'disabled')

    def stop_all_output(self):
        if self.capture or self.sequence:
            self.abort_capture()
        else:
            self.keyboard_control.stop()
            self.dualsense.stop()
            self.send_stop()
            self.clear_all_key_highlights()

    def measured_vector(self, field, now):
        timestamp = field['timestamp_us']
        if self.mag.tmag_enabled is False or not self.mag.is_connected() or timestamp == 0:
            self._tmag_sample = (None, 0.0)
            return None
        last_timestamp, last_update = self._tmag_sample
        if timestamp != last_timestamp:
            self._tmag_sample = (timestamp, now)
        elif now - last_update > 0.5:
            return None
        return tuple(field[key] for key in ('bx_mT', 'by_mT', 'bz_mT'))

    def animate(self):
        now = time.perf_counter()
        label, amplitude, hz, command = self.mag.field_preview(now, DISPLAY_MAX_HZ)
        measured = self.measured_vector(self.mag.get_latest_coil_field(), now)
        self.visualization.draw_field(command, amplitude, measured if abs(hz) <= DISPLAY_MAX_HZ else None)
        if self._last_field_command != (label, amplitude, hz):
            self._last_field_command = (label, amplitude, hz)
            text = f'{amplitude:.3g} mT' if amplitude is not None else label.upper()
            self.lbl_field_output.configure(text=text)
            detail = label if amplitude is not None else ''
            if hz:
                detail = f'{label}  ·  {hz:g} Hz  ·  Peak'
            if abs(hz) > DISPLAY_MAX_HZ:
                detail += f'  ·  {DISPLAY_MAX_HZ:g} Hz preview'
            self.lbl_field_waveform.configure(text=detail)
            if detail:
                self.lbl_field_waveform.pack(before=self.lbl_measured_output, anchor='w', padx=10)
            else:
                self.lbl_field_waveform.pack_forget()
        # Sample against a monotonic clock, at a target above twice the display frequency.
        self.after(7 if hz else 33, self.animate)

    def toggle_field_log(self):
        if self.record_switch.get() and (not self.mag.is_connected() or self.mag.tmag_enabled is False):
            self.lbl_log_status.configure(text='Connect the Teensy to record.', text_color=RED)
        elif self.record_switch.get():
            self.start_field_log()
        else:
            self.stop_field_log()
        self.sync_record_switch()
        if self.lbl_log_status.cget('text'):
            if self.mag.is_logging():
                self.lbl_log_status.configure(text='Recording CSV')
            elif self.lbl_log_status.cget('text').startswith('CSV saved:'):
                self.lbl_log_status.configure(text='CSV saved')
            self.lbl_log_status.pack(anchor='w', padx=10, pady=(0, 7))

    def sync_record_switch(self):
        logging = self.mag.is_logging()
        if logging != bool(self.record_switch.get()):
            if logging:
                self.record_switch.select()
            else:
                self.record_switch.deselect()
                if not self.mag.is_connected() and self.lbl_log_status.cget('text').startswith('Recording CSV'):
                    self.lbl_log_status.configure(text='Recording ended on disconnect.', text_color=MUTED)

    def poll_live_field(self):
        try:
            self.sync_tmag()
            field = self.mag.get_latest_coil_field()
            measured = self.measured_vector(field, time.perf_counter())
            for label, value in zip(self.axis_metrics, measured or (None,) * 3):
                label.configure(text='—' if value is None else f'{value:.3f}')
            rate = field.get('sample_rate_hz', 0.0) if measured else 0.0
            self.lbl_measured_output.configure(
                text=f'TMAG  ·  {math.hypot(*measured):.3f} mT' if measured else 'TMAG  ·  No live reading')
            status = 'TMAG paused' if self.mag.tmag_enabled is False else 'Waiting for TMAG'
            if measured:
                status = f'mT  ·  {rate:.0f} Hz'
            self.lbl_live_mag.configure(text=status)
            if hasattr(self, 'lbl_measure_rate'):
                bad = field.get('bad_packets', 0)
                self.lbl_measure_rate.configure(text=f'Rate: {rate:5.0f} Hz | Target: 5000 Hz | Bad packets: {bad} | Window: 5 s | Y-axis: ±25 mT')
            if self.tabview.get() == 'Magnetic Field Measurements':
                history = self.mag.get_coil_field_history() if self.mag.is_connected() else []
                self.update_measurement_plots(history)
            self.sync_record_switch()
            self.render_driver_status(self.mag.are_drivers_enabled())
        except Exception as exc:
            self.lbl_live_mag.configure(text=f'Live field read error: {exc}')
        self.after(33, self.poll_live_field)

    def update_basic_calibrated_limit(self):
        super().update_basic_calibrated_limit()
        if self.mag.layout in COIL_LAYOUTS and self.mag.helm_profile is None:
            self.lbl_basic_limit.configure(text='Calibration required before field control',text_color=MUTED)

    def set_driver_ui_state(self, enabled, message=None):
        self.drivers_enabled = bool(enabled)
        self.render_driver_status(enabled)

    def set_driver_ui_error(self, message):
        self.mag.driver_error = message
        self.render_driver_status(self.mag.are_drivers_enabled())

    def render_driver_status(self, enabled):
        error = self.mag.driver_error
        if error:
            status, color = 'ERROR', RED
        elif not self.mag.is_connected():
            status, color = 'DISCONNECTED', MUTED
        elif enabled:
            status, color = 'ON', ACCENT
        else:
            status, color = 'OFF', MUTED
        if (status, error) == self._last_driver_status:
            return
        self._last_driver_status = (status, error)
        self.lbl_driver_status.configure(text=status, text_color=color)
        if error:
            self.lbl_driver_error.configure(text=error)
            self.lbl_driver_error.pack(after=self.lbl_driver_status, anchor='w', padx=10)
        else:
            self.lbl_driver_error.pack_forget()

    def setup_control_basic_tab(self):
        self.tab_basic=self.tabview.tab('Basic')
        self.tab_basic.grid_columnconfigure(0,weight=1);self.tab_basic.grid_rowconfigure(0,weight=1)
        self.basic_main=ctk.CTkScrollableFrame(self.tab_basic,fg_color=BG,corner_radius=0)
        self.basic_main.grid(row=0,column=0,sticky='nsew',padx=4,pady=4)
        self.basic_main.grid_columnconfigure(0,weight=1)
        self.basic_controls_card=card(self.basic_main)
        self.basic_controls_card.grid(row=0,column=0,sticky='ew',padx=8,pady=(6,12))
        for col in range(6):self.basic_controls_card.grid_columnconfigure(col,weight=1)
        ctk.CTkLabel(self.basic_controls_card,text='Field command',font=('Segoe UI',20,'bold')).grid(row=0,column=0,columnspan=6,sticky='w',padx=18,pady=(14,8))
        self.wave_mode=ctk.StringVar(value='Unidirectional')
        self.wave_type=ctk.CTkSegmentedButton(self.basic_controls_card,values=['Unidirectional','Sinusoid','Square'],
            variable=self.wave_mode,command=self.on_basic_mode_change,height=34,font=('Segoe UI',13))
        self.wave_type.grid(row=1,column=0,columnspan=6,sticky='ew',padx=18,pady=(0,12))
        for col,text in ((0,'Frequency / Hz'),(3,'Field strength / mT')):
            ctk.CTkLabel(self.basic_controls_card,text=text,text_color=MUTED).grid(row=2,column=col,columnspan=3,sticky='w',padx=18)
        self.entry_hz=ctk.CTkEntry(self.basic_controls_card,height=36);self.entry_hz.insert(0,'1.0')
        self.entry_hz.grid(row=3,column=0,columnspan=3,sticky='ew',padx=(18,8),pady=(4,8))
        self.entry_amp=ctk.CTkEntry(self.basic_controls_card,height=36);self.entry_amp.insert(0,'1.0')
        self.entry_amp.grid(row=3,column=3,columnspan=3,sticky='ew',padx=(8,18),pady=(4,8))
        self.lbl_basic_limit=ctk.CTkLabel(self.basic_controls_card,text='',text_color=ACCENT,anchor='w')
        self.lbl_basic_limit.grid(row=4,column=0,columnspan=6,sticky='ew',padx=18)
        self.coord_var=ctk.StringVar(value='Cartesian')
        self.radio_cart=ctk.CTkRadioButton(self.basic_controls_card,text='Cartesian',variable=self.coord_var,value='Cartesian',command=self.update_coord_labels)
        self.radio_cart.grid(row=5,column=0,columnspan=3,sticky='w',padx=18,pady=10)
        self.radio_sph=ctk.CTkRadioButton(self.basic_controls_card,text='Spherical',variable=self.coord_var,value='Spherical',command=self.update_coord_labels)
        self.radio_sph.grid(row=5,column=3,columnspan=3,sticky='w',padx=18,pady=10)
        for i,name in enumerate(('v1','v2','v3')):
            label=ctk.CTkLabel(self.basic_controls_card,text='XYZ'[i]+':',anchor='w',font=('Segoe UI',13,'bold'))
            label.grid(row=6,column=i*2,columnspan=2,sticky='w',padx=18)
            setattr(self,'lbl_'+name,label)
            entry=ctk.CTkEntry(self.basic_controls_card,width=100,height=36);entry.insert(0,('0','0','1')[i])
            entry.grid(row=7,column=i*2,columnspan=2,sticky='ew',padx=(18,8 if i<2 else 18),pady=(3,12))
            setattr(self,'entry_'+name,entry)
        self.btn_run=ctk.CTkButton(self.basic_controls_card,text='Apply field',command=self.send_basic_command,height=38)
        self.btn_run.grid(row=8,column=0,columnspan=3,sticky='ew',padx=(18,8),pady=8)
        self.btn_stop=ctk.CTkButton(self.basic_controls_card,text='Stop field',command=self.send_stop,height=38,fg_color=RED)
        self.btn_stop.grid(row=8,column=3,columnspan=3,sticky='ew',padx=(8,18),pady=8)
        self.lbl_basic_status=ctk.CTkLabel(self.basic_controls_card,text='Field command: idle',text_color=MUTED,anchor='w',wraplength=600)
        self.lbl_basic_status.grid(row=9,column=0,columnspan=6,sticky='ew',padx=18,pady=(0,12))
        self.setup_calibration_ui()
        for entry in (self.entry_hz,self.entry_amp,self.entry_v1,self.entry_v2,self.entry_v3):
            entry.bind('<KeyRelease>',self.schedule_basic_limit_update)
        self.update_basic_calibrated_limit()

    def setup_keyboard_ui(self):
        self.tab_keyboard=self.tabview.tab('Keyboard')
        self.tab_keyboard.grid_columnconfigure(0,weight=1);self.tab_keyboard.grid_rowconfigure(0,weight=1)
        self.kb_main=ctk.CTkScrollableFrame(self.tab_keyboard,fg_color=BG,corner_radius=0)
        self.kb_main.grid(row=0,column=0,sticky='nsew',padx=4,pady=4)
        self.kb_main.grid_columnconfigure(0,weight=1)
        self.kb_status_frame=card(self.kb_main);self.kb_status_frame.grid(row=0,column=0,sticky='ew',padx=8,pady=(6,10))
        self.kb_status_frame.grid_columnconfigure(0,weight=1)
        self.lbl_kb_title=ctk.CTkLabel(self.kb_status_frame,text='Keyboard control',font=('Segoe UI',20,'bold'))
        self.lbl_kb_title.grid(row=0,column=0,sticky='w',padx=16,pady=(12,5))
        self.lbl_kb_status=ctk.CTkLabel(self.kb_status_frame,text='Current Command: Stopped',font=('Segoe UI',12,'bold'),text_color=MUTED)
        self.lbl_kb_status.grid(row=0,column=1,sticky='e',padx=16,pady=(12,5))
        self.lbl_kb_info=ctk.CTkLabel(self.kb_status_frame,text='W A S D Z X toggle motion. SPACE stops. T/Y adjust mT; O/P adjust Hz.',text_color=MUTED,wraplength=620,justify='left',anchor='w')
        self.lbl_kb_info.grid(row=1,column=0,columnspan=2,sticky='ew',padx=16,pady=(0,12))
        self.kb_controls=card(self.kb_main);self.kb_controls.grid(row=1,column=0,sticky='ew',padx=8,pady=(0,10))
        self.kb_controls.grid_columnconfigure((1,3),weight=1)
        for col,text in ((0,'Frequency / Hz'),(2,'Strength / mT')):
            ctk.CTkLabel(self.kb_controls,text=text,font=('Segoe UI',13,'bold')).grid(row=0,column=col,padx=(14,8),pady=12)
        self.entry_kb_hz=ctk.CTkEntry(self.kb_controls,width=90,height=36);self.entry_kb_hz.insert(0,'10.0')
        self.entry_kb_hz.grid(row=0,column=1,sticky='ew',pady=12,padx=(0,12))
        self.entry_kb_amp=ctk.CTkEntry(self.kb_controls,width=90,height=36);self.entry_kb_amp.insert(0,'5.0')
        self.entry_kb_amp.grid(row=0,column=3,sticky='ew',pady=12,padx=(0,14))
        self.kb_command_area=ctk.CTkFrame(self.kb_main,fg_color='transparent')
        self.kb_command_area.grid(row=2,column=0,sticky='ew',padx=8,pady=0)
        self.kb_command_area.grid_columnconfigure(0,weight=3);self.kb_command_area.grid_columnconfigure((1,2),weight=2)
        for col,name,title in ((0,'move_frame','Move'),(1,'rotate_frame','Rotate'),(2,'stop_frame','Stop')):
            frame=card(self.kb_command_area);frame.grid(row=0,column=col,sticky='nsew',padx=(0,8) if col<2 else 0,pady=(0,10))
            setattr(self,name,frame)
            if col<2:
                frame.grid_columnconfigure(tuple(range(3 if col==0 else 2)),weight=1)
                ctk.CTkLabel(frame,text=title,font=('Segoe UI',15,'bold')).grid(row=0,column=0,columnspan=3 if col==0 else 2,pady=(10,4))
            else:ctk.CTkLabel(frame,text=title,font=('Segoe UI',15,'bold')).pack(pady=(10,12))
        for key,parent,row,col in [('w',self.move_frame,1,1),('a',self.move_frame,2,0),('s',self.move_frame,2,1),('d',self.move_frame,2,2),('z',self.rotate_frame,1,0),('x',self.rotate_frame,1,1)]:
            button=self.create_key_button(parent,key.upper(),lambda k=key:self.start_keyboard_command(k))
            button.grid(row=row,column=col,sticky='ew',padx=6,pady=(4,10));self.key_widgets[key]=button
        self.btn_kb_stop=ctk.CTkButton(self.stop_frame,text='STOP',command=self.keyboard_stop,width=105,height=56,fg_color=RED,font=('Segoe UI',18,'bold'))
        self.btn_kb_stop.pack(padx=12,pady=(4,10))
        self.lbl_stop_hint=ctk.CTkLabel(self.stop_frame,text='or press SPACE',font=('Segoe UI',12),text_color=MUTED)
        self.lbl_stop_hint.pack(padx=8,pady=(0,10))
        self.kb_directions_frame=card(self.kb_main);self.kb_directions_frame.grid(row=3,column=0,sticky='ew',padx=8,pady=(0,12))
        self.lbl_kb_directions=ctk.CTkLabel(self.kb_directions_frame,
            text='W / S  Forward / backward (YZ)     A / D  Left / right (XZ)\nZ / X  Counterclockwise / clockwise (XY)\nT / Y  Increase / decrease field strength     O / P  Increase / decrease frequency',
            font=('Segoe UI',12),text_color=MUTED,justify='left',wraplength=620)
        self.lbl_kb_directions.pack(anchor='w',padx=16,pady=12)

    def create_key_button(self,parent,key_text,command):
        return ctk.CTkButton(parent,text=key_text,command=command,width=62,height=56,corner_radius=9,
            fg_color='#e8eff5',hover_color='#d7e4ed',text_color=INK,font=('Segoe UI',22,'bold'))

    def set_key_highlight(self,key,pressed):
        if key in self.key_widgets:
            self.key_widgets[key].configure(fg_color=ACCENT if pressed else '#e8eff5',
                hover_color=ACCENT if pressed else '#d7e4ed',text_color=CARD if pressed else INK)

    def setup_mode_header(self):
        for child in self.title_card.winfo_children():child.pack_forget()
        self.title_card.grid_columnconfigure(0,weight=1)
        self.lbl_main_title.configure(text='Magnetic actuation',font=('Segoe UI',20,'bold'),anchor='w')
        self.lbl_main_title.grid(row=0,column=0,sticky='w',padx=16,pady=(12,2))
        self.layout_choice=ctk.CTkSegmentedButton(self.title_card,values=list(MODE_LABELS.values()),
            command=self.select_layout,height=34,font=('Segoe UI',12,'bold'))
        self.layout_choice.grid(row=0,column=1,sticky='e',padx=16,pady=(12,2))
        self.mode_description=ctk.CTkLabel(self.title_card,text='',font=('Segoe UI',12),anchor='w')
        self.mode_description.grid(row=1,column=0,columnspan=2,sticky='ew',padx=16)
        self.layout_notice=ctk.CTkLabel(self.title_card,text='',wraplength=760,anchor='w',justify='left',text_color=MUTED,font=('Segoe UI',11))
        self.layout_notice.grid(row=2,column=0,columnspan=2,sticky='ew',padx=16,pady=(0,8))

    def finish_ui_layout(self):
        self.configure(fg_color=BG)
        self.tab_container.configure(fg_color=BG,corner_radius=0)
        self.tab_container.grid_configure(padx=(0,12),pady=12)
        self.title_card.configure(fg_color=CARD,border_width=1,border_color=LINE)
        self.title_card.grid_configure(padx=0,pady=0)
        self.tabview.grid_configure(padx=0,pady=(8,0))
        self.tabview.configure(fg_color=BG,segmented_button_fg_color='#e4ebf2',
            segmented_button_unselected_color='#e4ebf2',segmented_button_selected_color='#c9e8e0',
            segmented_button_selected_hover_color='#b7ded4',text_color=INK,anchor='nw')
        self.tabview._button_height=34
        self.tabview._segmented_button.configure(height=34,font=('Segoe UI',13,'bold'))
        self.tabview._configure_grid();self.tabview._set_grid_segmented_button();self.tabview._set_grid_current_tab()
        # DualSense's long help and status are scrollable, while controls fit a row.
        self.ds_main.grid(row=0,column=0,sticky="nsew",padx=4,pady=4)
        self.ds_main.configure(fg_color=BG,corner_radius=0)
        for child in self.ds_status_card.winfo_children():child.pack_forget()
        self.ds_status_card.configure(border_width=1,border_color=LINE)
        self.ds_status_card.grid_columnconfigure((0,1),weight=1)
        heading=ctk.CTkLabel(self.ds_status_card,text='DualSense controller',font=('Segoe UI',20,'bold'))
        heading.grid(row=0,column=0,columnspan=2,sticky='w',padx=16,pady=(10,5))
        for label,row,col,span in ((self.lbl_ds_connection,1,0,1),(self.lbl_ds_output,1,1,1),
            (self.lbl_ds_mode,2,0,2),(self.lbl_ds_values,3,0,2),(self.lbl_ds_vector,4,0,2),(self.lbl_ds_rotation,5,0,2)):
            label.configure(anchor='w',font=('Segoe UI',13),height=24)
            label.grid(row=row,column=col,columnspan=span,sticky='ew',padx=16,pady=1)
        self.lbl_ds_rotation.grid_configure(pady=(1,9))
        self.ds_button_card.configure(border_width=1,border_color=LINE)
        self.lbl_ds_instructions.grid_configure(sticky='ew',padx=8,pady=(0,12),ipadx=12,ipady=12)
        self.lbl_ds_instructions.configure(fg_color=CARD,corner_radius=10,anchor='w')
        for i,button in enumerate((self.btn_ds_connect,self.btn_ds_stop,self.btn_ds_reset)):
            button.configure(width=150,height=36,font=('Segoe UI',12,'bold'))
            button.grid_configure(padx=6,sticky='ew')
            self.ds_button_card.grid_columnconfigure(i,weight=1)
        self.ds_status_card.grid_configure(padx=8,pady=(6,10),ipadx=0,ipady=4)
        self.ds_button_card.grid_configure(padx=8,pady=(0,10),ipadx=0,ipady=0)
        self.lbl_ds_instructions.configure(wraplength=650,font=('Segoe UI',12))
        # Original-system calibration toolbar: stack actions under the description.
        header=self.lbl_dynamic_profile.master
        buttons=[w for w in header.winfo_children() if isinstance(w,ctk.CTkFrame)]
        if buttons:buttons[0].grid_configure(row=2,column=0,columnspan=2,rowspan=1,sticky='w',padx=14,pady=(0,10))
        self.lbl_dynamic_profile.configure(wraplength=650,justify='left')
        self.lbl_dynamic_profile.grid_configure(columnspan=2)
        self.legacy_calibration_widgets[0].grid_configure(padx=8,pady=(6,10))
        self.legacy_calibration_widgets[1].grid_configure(padx=8,pady=(0,10))
        # Measurement controls no longer compete with the heading for width.
        header=self.lbl_measure_rate.master
        for child in header.winfo_children():
            if isinstance(child,ctk.CTkLabel) and child is not self.lbl_measure_rate:
                child.configure(font=('Segoe UI',19,'bold'));child.grid_configure(columnspan=2)
        controls=self.btn_measure_start.master
        controls.grid_configure(row=1,column=0,columnspan=2,rowspan=1,sticky='w',padx=8,pady=4)
        self.btn_measure_start.configure(text='Start recording',width=150,height=32)
        self.btn_measure_stop.configure(text='Stop recording',width=150,height=32)
        self.lbl_measure_rate.configure(font=('Segoe UI',11),wraplength=650,justify='left')
        self.lbl_measure_rate.grid_configure(row=2,column=0,columnspan=2,padx=12,pady=4)
        diag=self.btn_diag_read.master;diag.grid_configure(row=3,column=0,columnspan=2,padx=12,pady=(4,8))
        self.btn_diag_read.configure(text='Read diagnostics',width=140)
        self.btn_diag_reset.configure(text='Reset diagnostics',width=130)
        self.lbl_diag_status.grid_configure(row=1,column=0,columnspan=3,pady=(3,0),sticky='w')
        self.style_tree(self)
        def compact_sidebar(widget):
            if isinstance(widget,ctk.CTkLabel):widget.configure(height=20)
            for child in widget.winfo_children():compact_sidebar(child)
        compact_sidebar(self.frame_left)
        scaling=self._get_window_scaling()
        width=min(1380,max(1100,self.winfo_screenwidth()-40))
        height=min(840,max(680,self.winfo_screenheight()-84))
        self.minsize(1000,620)
        self.geometry(f'{width}x{height}')
        self._startup_maximize = self.after(350,lambda:self.state('zoomed') if self.state()!='withdrawn' else None)

    def style_tree(self,widget):
        color_map={'#EFEFEF':CARD,'#F6F6F6':CARD,'#F7F7F7':CARD,'#D9D9D9':BG,
            '#1a5c28':ACCENT,'#17a2b8':ACCENT,'#dc3545':RED,'#6c757d':'#64748b',
            '#555555':MUTED,'#6F6F6F':MUTED,'gray':MUTED,'black':INK,'#e7f1ea':'#eaf5f1'}
        if isinstance(widget,(ctk.CTkLabel,ctk.CTkButton,ctk.CTkEntry,ctk.CTkOptionMenu,ctk.CTkSegmentedButton,ctk.CTkRadioButton)):
            font=widget.cget('font')
            if isinstance(font,ctk.CTkFont):
                family=font.cget('family')
                font.configure(family='Consolas' if family=='Consolas' else 'Segoe UI',size=min(font.cget('size'),20))
        if isinstance(widget,(ctk.CTkFrame,ctk.CTkLabel,ctk.CTkButton)):
            for key in ('fg_color','text_color'):
                try:
                    value=widget.cget(key)
                    if isinstance(value,str) and value in color_map:widget.configure(**{key:color_map[value]})
                except ValueError:pass
        wrapped=[w for w in widget.winfo_children() if isinstance(w,ctk.CTkLabel) and w.cget('wraplength')]
        if wrapped:
            last=[None]
            def resize(event,labels=wrapped,last=last):
                if event.width==last[0] or event.width<100:return
                last[0]=event.width
                for label in labels:label.configure(wraplength=max(120,int(event.width/label._get_widget_scaling())-32))
            widget.bind('<Configure>',resize,add='+')
        for child in widget.winfo_children():self.style_tree(child)
