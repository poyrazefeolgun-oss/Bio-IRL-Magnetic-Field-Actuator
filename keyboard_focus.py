"""Keyboard control focus and committed numeric values for both system modes."""
import math
import re
import time
import sys
import tkinter as tk
import customtkinter as ctk

PARTIAL_NUMBER=re.compile(r'^[+-]?(?:\d*(?:\.\d*)?)(?:[eE][+-]?\d*)?$')

from helmholtz_profile import COIL_LAYOUTS, HELMHOLTZ_MAX_HZ


class KeyboardFocusMixin:
    @staticmethod
    def is_text_editor(widget):
        while widget is not None:
            if isinstance(widget,(ctk.CTkEntry,ctk.CTkTextbox,tk.Entry,tk.Text,tk.Spinbox)):
                return True
            if widget.winfo_class() in ('Entry','TEntry','Text','Spinbox','TSpinbox','TCombobox'):
                return True
            widget=getattr(widget,'master',None)
        return False

    def setup_keyboard_focus(self):
        self._keyboard_last_values={}
        self._keyboard_down=set()
        self.remember_keyboard_values()
        self.refresh_keyboard_help()
        validator=self.register(lambda proposed:bool(PARTIAL_NUMBER.fullmatch(proposed)))
        for entry in (self.entry_kb_hz,self.entry_kb_amp):
            inner=entry._entry
            inner.configure(validate='key',validatecommand=(validator,'%P'))
            inner.bind('<FocusIn>',self.keyboard_edit_started,add='+')
            inner.bind('<FocusOut>',lambda event:self.commit_keyboard_values(),add='+')
            inner.bind('<Return>',self.finish_keyboard_edit,add='+')
            inner.bind('<KP_Enter>',self.finish_keyboard_edit,add='+')
            inner.bind('<Escape>',self.cancel_keyboard_edit,add='+')
            # Widget bindings run before Tk's Entry class can insert a space.
            inner.bind('<space>',self.keyboard_space_stop,add='+')
        self.bind_all('<Button-1>',self.keyboard_background_click,add='+')
        self.tabview.configure(command=self.keyboard_tab_changed)
        self.bind('<FocusOut>',self.keyboard_focus_left,add='+')

    def refresh_keyboard_help(self):
        self.lbl_kb_info.configure(text='Enter applies values to the active direction. WASDZX: move | SPACE: stop | T/Y: mT | O/P: Hz.')

    def keyboard_edit_started(self,event=None):
        self.keyboard_adjust_active.clear();self._keyboard_down.clear()
        self.remember_keyboard_values()

    def remember_keyboard_values(self):
        if not hasattr(self,'_keyboard_last_values'):return
        saved=self._keyboard_last_values.setdefault(self.mag.layout,{})
        for name,entry in (('hz',self.entry_kb_hz),('amp',self.entry_kb_amp)):
            try:
                value=float(entry.get())
                if self.keyboard_value_valid(name,value):saved[name]=entry.get()
            except ValueError:pass

    def keyboard_value_valid(self,name,value):
        if not math.isfinite(value):return False
        return abs(value)<=(HELMHOLTZ_MAX_HZ if self.mag.layout in COIL_LAYOUTS else 500) if name=='hz' else 0<=value<=25

    def commit_keyboard_values(self):
        if not hasattr(self,'_keyboard_last_values'):return True
        saved=self._keyboard_last_values.setdefault(self.mag.layout,{})
        invalid=[]
        for name,entry in (('hz',self.entry_kb_hz),('amp',self.entry_kb_amp)):
            try:
                value=float(entry.get())
                valid=self.keyboard_value_valid(name,value)
            except ValueError:valid=False
            if valid:
                saved[name]=entry.get()
                entry.configure(border_color='#c7d3df')
            else:
                invalid.append('frequency' if name=='hz' else 'field strength')
                if name in saved:self.set_entry(entry,saved[name])
                entry.configure(border_color='#c43e4a')
        if invalid:
            self.keyboard_adjust_active.clear()
            self.lbl_kb_status.configure(text='Invalid '+', '.join(invalid)+': previous valid value restored.',text_color='#c43e4a')
        return not invalid

    def finish_keyboard_edit(self,event=None):
        if event is not None:
            key=event.keysym.lower()
            if key in self._keyboard_down:return 'break'
            self._keyboard_down.add(key)
        if self.commit_keyboard_values():
            active_key=self.keyboard_control.active_key
            if active_key is not None:
                # Resend directly: the toggle path would stop the active direction.
                result=self.keyboard_control.send_command(active_key,self.entry_kb_amp.get(),self.entry_kb_hz.get())
                self.apply_keyboard_result(result)
            self.focus_set()
        return 'break'

    def cancel_keyboard_edit(self,event=None):
        saved=self._keyboard_last_values.get(self.mag.layout,{})
        for name,entry in (('hz',self.entry_kb_hz),('amp',self.entry_kb_amp)):
            if name in saved:self.set_entry(entry,saved[name])
        self.focus_set()
        return 'break'

    def keyboard_background_click(self,event):
        if self.tabview.get()!='Keyboard':return
        focused=self.focus_get()
        editing=self.is_text_editor(focused)
        if editing and not self.is_text_editor(event.widget):
            self.commit_keyboard_values()
            self.focus_set()

    def keyboard_tab_changed(self):
        self.keyboard_adjust_active.clear();self._keyboard_down.clear()
        self.commit_keyboard_values()
        self.focus_set()

    def keyboard_space_stop(self,event=None):
        if self.tabview.get()=='Keyboard':
            self.keyboard_adjust_active.clear()
            self.keyboard_stop()
            return 'break'

    def keyboard_focus_left(self,event):
        def clear_if_outside():
            if self.focus_get() is None:
                self.keyboard_adjust_active.clear();self._keyboard_down.clear()
        self.after_idle(clear_if_outside)

    def on_key_press(self,event):
        if self.tabview.get()!='Keyboard':return
        key=event.keysym.lower()
        if key=='space':return self.keyboard_space_stop()
        if key in ('return','kp_enter'):return self.finish_keyboard_edit(event)
        # CTkEntry's actual focused widget is its inner tkinter.Entry.
        if self.is_text_editor(self.focus_get()):return
        # Windows Tk uses bit 0x8 for Num Lock, not Alt. Blocking it
        # suppresses every physical movement key on a Num-Lock keyboard.
        alt_mask=0x20000 if sys.platform=='win32' else 0x8
        if event.state & (0x4 | alt_mask):return
        controls=set(self.keyboard_control.valid_keys())|{'t','y','o','p'}
        if key not in controls:return
        if key in self._keyboard_down:return 'break'
        self._keyboard_down.add(key)
        if not self.commit_keyboard_values():return 'break'
        if key in ('t','y','o','p'):
            self.keyboard_adjust_active[key]=time.time()
            self.apply_keyboard_adjustment(key,initial_press=True)
        else:self.start_keyboard_command(key)
        return 'break'

    def on_key_release(self,event):
        key=event.keysym.lower()
        if hasattr(self,'_keyboard_down'):self._keyboard_down.discard(key)
        self.keyboard_adjust_active.pop(key,None)

    def start_keyboard_command(self,key):
        if self.commit_keyboard_values():
            self.focus_set()
            super().start_keyboard_command(key)
