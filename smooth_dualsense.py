"""Gradual Helmholtz driving controls; original-system controller logic is inherited."""
import math
import time
from helmholtz_profile import COIL_LAYOUTS, HELMHOLTZ_MAX_HZ
from dataclasses import dataclass
from GUI_Helper_DualSense_Lib import DualSenseManager, VectorMath


@dataclass
class DrivingSettings:
    deadzone: float = .15
    steering_deg_s: float = 80
    tilt_deg_s: float = 30
    smoothing_s: float = .18
    acceleration_s: float = 5
    braking_s: float = 1.5
    coast_s: float = 3

    def validate(self):
        bounds={'deadzone':(.05,.35),'steering_deg_s':(15,180),'tilt_deg_s':(5,90),
                'smoothing_s':(.05,.6),'acceleration_s':(2,12),'braking_s':(.4,5),'coast_s':(1,8)}
        for name,(lo,hi) in bounds.items():
            value=float(getattr(self,name))
            if not math.isfinite(value) or not lo<=value<=hi:
                raise ValueError(f'{name}: enter a value between {lo:g} and {hi:g}.')
            setattr(self,name,value)
        return self


class StickFilter:
    def __init__(self):self.active=False
    def reset(self):self.active=False
    def apply(self,x,y,deadzone):
        radius=min(1,math.hypot(x,y))
        release=max(.02,deadzone-.05)
        if self.active:
            if radius<=release:self.active=False
        elif radius>=deadzone:self.active=True
        if not self.active:return (0.,0.)
        magnitude=max(0,(radius-release)/(1-release))**1.8
        raw_radius=math.hypot(x,y)
        return (x/raw_radius*magnitude,y/raw_radius*magnitude) if raw_radius else (0.,0.)


def approach(value,target,step):
    return min(target,value+step) if value<target else max(target,value-step)


class SmoothDualSenseManager(DualSenseManager):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.driving_settings=DrivingSettings()
        self.left_filter=StickFilter();self.right_filter=StickFilter()
        self.heading_deg=0.;self.steering_rate=0.;self.tilt_rate=0.
        self.output_amp=0.;self.precision=False;self.leveling=False
        self.reverse_ready=True;self.forward_ready=True;self.braking=False
        self._held={};self._smooth_time=None
        self.control_message='X enables output; Triangle changes static / driving while stopped.'

    @property
    def smooth(self):return getattr(self.mag,'layout','legacy') in COIL_LAYOUTS

    def on_layout_selected(self):
        self.left_filter.reset();self.right_filter.reset()
        self.steering_rate=self.tilt_rate=0.;self.leveling=False
        self.output_amp=0.
        if self.smooth:self.freq=0.;self.rotation_sign=1
        self.braking=False;self.reverse_ready=self.forward_ready=True
        self._held.clear();self._smooth_time=None
        if self.smooth:
            x,y=self.vector[:2]
            if self.mode!='unidirectional':x,y=y,-x
            if math.hypot(x,y)>1e-6:self.heading_deg=math.degrees(math.atan2(y,x))
            self.update_vector()

    def stop(self):
        super().stop()
        self.output_amp=0.;self.braking=False
        self.steering_rate=self.tilt_rate=0.

    def reset(self):
        super().reset()
        self.heading_deg=0.;self.on_layout_selected()

    def connect(self):
        result=super().connect()
        if result and self.smooth:self.stop();self.on_layout_selected()
        return result

    def emergency_stop(self, message='Immediate stop requested.'):
        self.stop()
        if not self.mag.is_connected():
            self.control_message = message + ' Teensy disconnected; enable state unknown.'
            return
        try:
            self.mag.drivers_off()
        except Exception as exc:
            self.last_error = f'Enable OFF not acknowledged: {exc}'
            self.control_message = message + ' ' + self.last_error
        else:
            self.control_message = message + ' Teensy acknowledged enable OFF.'

    def update(self,active=True):
        if not self.smooth:return super().update(active)
        if not self.connected or self.ds is None:return
        try:
            if getattr(self.ds,'connected',True) is False:
                raise ConnectionError('DualSense HID connection lost.')
            thread=getattr(self.ds,'report_thread',None)
            if thread is not None and not thread.is_alive():
                raise ConnectionError('DualSense input thread stopped.')
            now=time.perf_counter()
            dt=.05 if self._smooth_time is None else min(.1,max(.001,now-self._smooth_time))
            self._smooth_time=now
            if active:self.process_input(dt)
            else:
                circle=self.safe_state_bool(self.ds.state,['circle','Circle','btn_circle'])
                if circle and not getattr(self,'_inactive_circle',False):self.emergency_stop()
                self._inactive_circle=circle
                if self.output_on and self.mode!='unidirectional':
                    self.stop();self.control_message='Driving paused on leaving the controller tab.'
        except Exception as exc:
            self.last_error=str(exc)
            try:self.emergency_stop('Controller connection lost. Stop requested.')
            finally:self.connected=False

    def update_vector(self):
        heading=math.radians(self.heading_deg)
        self.last_left_xy=(math.cos(heading),math.sin(heading))
        x,y=self.last_left_xy
        if self.mode!='unidirectional':x,y=-y,x
        theta=math.radians(self.theta_deg)
        self.vector=(math.cos(theta)*x,math.cos(theta)*y,math.sin(theta))

    def step_steering(self,lx,ly,rx,ry,dt):
        cfg=self.driving_settings
        x,_=self.left_filter.apply(lx,ly,cfg.deadzone)
        _,y=self.right_filter.apply(rx,ry,cfg.deadzone)
        factor=.3 if self.precision else 1.
        speed_fraction=abs(self.freq)/max(.1,self.max_freq) if self.mode!='unidirectional' else 0
        target=-x*cfg.steering_deg_s*factor/(1+.8*speed_fraction)
        blend=1-math.exp(-dt/cfg.smoothing_s)
        self.steering_rate+=(target-self.steering_rate)*blend
        if not self.left_filter.active:self.steering_rate=0
        self.heading_deg=(self.heading_deg+self.steering_rate*dt+180)%360-180
        if self.leveling:
            self.theta_deg=approach(self.theta_deg,0,cfg.tilt_deg_s*factor*dt)
            self.tilt_rate=0
            if abs(self.theta_deg)<1e-9:self.leveling=False
        else:
            target=-y*cfg.tilt_deg_s*factor
            self.tilt_rate+=(target-self.tilt_rate)*blend
            if not self.right_filter.active:self.tilt_rate=0
            self.theta_deg=VectorMath.clamp(self.theta_deg+self.tilt_rate*dt,-90,90)
        self.update_vector()

    @staticmethod
    def pedal(value):
        return max(0,(value-.05)/.95)**1.6 if value>.05 else 0.

    def step_pedals(self,l2,r2,dt):
        cfg=self.driving_settings
        left,right=self.pedal(l2),self.pedal(r2)
        accel=self.max_freq/cfg.acceleration_s*(.3 if self.precision else 1.)
        brake=self.max_freq/cfg.braking_s
        if left==0:self.reverse_ready=True
        if right==0:self.forward_ready=True
        if self.braking or (left>0 and right>0):
            self.freq=approach(self.freq,0,brake*dt)
            self.reverse_ready=self.forward_ready=False
            if self.freq==0:self.braking=False
        elif left>0:
            if self.freq>0:
                self.freq=approach(self.freq,0,brake*left*dt);self.reverse_ready=False
            elif self.reverse_ready:self.freq-=accel*left*dt
        elif right>0:
            if self.freq<0:
                self.freq=approach(self.freq,0,brake*right*dt);self.forward_ready=False
            elif self.forward_ready:self.freq+=accel*right*dt
        else:self.freq=approach(self.freq,0,self.max_freq/cfg.coast_s*dt)
        self.freq=VectorMath.clamp(self.freq,-self.max_freq,self.max_freq)
        if abs(self.freq)<1e-9:self.freq=0.

    def button_adjustment(self,name,held,edge,dt,click,rate):
        self._held[name]=self._held.get(name,0)+dt if held else 0
        return click if edge else rate*dt if self._held[name]>.5 else 0

    def process_input(self,dt):
        if not self.smooth:return super().process_input(dt)
        dt=min(.1,max(0,dt));state=self.ds.state
        def read(names,default=0):return self.safe_state_value(state,names,default)
        def button(names):return self.safe_state_bool(state,names)
        values={
            'cross':button(['cross','Cross','btn_cross','x']),
            'circle':button(['circle','Circle','btn_circle']),
            'square':button(['square','Square','btn_square']),
            'triangle':button(['triangle','Triangle','btn_triangle']),
            'l1':button(['L1','l1','btn_l1']),'r1':button(['R1','r1','btn_r1']),
            'l3':button(['L3','l3','btn_l3','left_stick_button']),
            'r3':button(['R3','r3','btn_r3','right_stick_button']),
            'up':button(['DpadUp','dpad_up','up','Up']),
            'down':button(['DpadDown','dpad_down','down','Down'])}
        dpad=read(['dpad','Dpad','DPad','hat'],None)
        if dpad is not None:
            values['up'] |= self.dpad_matches(dpad,'up')
            values['down'] |= self.dpad_matches(dpad,'down')
        edges={name:self.button_pressed_now(name,value) for name,value in values.items()}
        if values['circle']:
            if edges['circle']:self.emergency_stop()
            return
        if getattr(self.mag,'calibration_active',False):
            self.output_on=False;self.freq=0.;self.output_amp=0.
            self.control_message='Automatic calibration owns the outputs. Circle stops it.'
            return
        if edges['triangle']:
            if abs(self.freq)>.01:self.control_message='Brake to zero before changing static / driving mode.'
            else:
                self.stop()
                self.mode='sinusoid' if self.mode=='unidirectional' else 'unidirectional'
                self.update_vector()
                self.control_message='Driving mode selected. Press X to enable.' if self.mode=='sinusoid' else 'Static mode selected. Press X to enable.'
        if edges['cross']:
            if self.output_on:self.stop();self.control_message='Output OFF.'
            elif not self.mag.is_connected() or getattr(self.mag,'helm_profile',None) is None:
                self.control_message='Connect and apply a measured Helmholtz profile before enabling output.'
            else:
                self.output_on=True;self.output_amp=0.;self.freq=0.;self.last_command=None
                self.control_message='Output ON. Field strength ramps up gradually.'
        self.precision=values['l3']
        if edges['r3']:self.leveling=True
        def stick(names):return self.normalize_stick_value(read(names))
        self.step_steering(stick(['LX','leftX','left_x']),stick(['LY','leftY','left_y']),
            stick(['RX','rightX','right_x']),stick(['RY','rightY','right_y']),dt)
        r2=self.normalize_trigger_value(read(['R2_value','r2_value','R2Value','right_trigger']))
        l2=self.normalize_trigger_value(read(['L2_value','l2_value','L2Value','left_trigger']))
        self.max_freq+=self.button_adjustment('r1',values['r1'],edges['r1'],dt,.1,.4)
        self.max_freq-=self.button_adjustment('l1',values['l1'],edges['l1'],dt,.1,.4)
        self.max_freq=VectorMath.clamp(self.max_freq, .1, HELMHOLTZ_MAX_HZ)
        self.amp+=self.button_adjustment('up',values['up'],edges['up'],dt,.1,.4)
        self.amp-=self.button_adjustment('down',values['down'],edges['down'],dt,.1,.4)
        if self.output_on:
            if self.mode=='unidirectional':
                self.freq=0.
                if edges['square']:self.braking=True
                if self.braking:
                    self.amp=0.
                    if self.output_amp==0 and max(l2,r2)<=.05:self.braking=False
                else:self.amp+=(self.pedal(r2)-self.pedal(l2))*dt*(.3 if self.precision else 1.)
            else:
                if edges['square']:self.braking=True;self.control_message='Braking to zero rotation frequency.'
                self.step_pedals(l2,r2,dt)
        else:self.freq=0.
        limit=self.get_current_max_amplitude()
        self.amp=VectorMath.clamp(self.amp,0,min(20,limit if limit is not None else 20))
        self.output_amp=approach(self.output_amp,self.amp,dt*(.3 if self.precision else 1.)) if self.output_on else 0.
        if limit is not None:self.output_amp=min(self.output_amp,limit)
        self.update_rumble()
        if self.output_on:self.send_live_command()

    def send_live_command(self):
        if not self.smooth:return super().send_live_command()
        key=(self.mode,*(round(v,5) for v in self.vector),round(self.output_amp,4),round(self.freq,4))
        if key==self.last_command:return
        self.last_command=key
        if self.mode=='unidirectional':self.mag.f1(*self.vector,self.output_amp)
        else:self.mag.f2(*self.vector,self.output_amp,self.freq)

    def get_display_state(self):
        state=super().get_display_state()
        if self.smooth:state.update(output_amp=self.output_amp,heading_deg=self.heading_deg,precision=self.precision,control_message=self.control_message)
        return state
