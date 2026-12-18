import unittest
from types import SimpleNamespace
from helmholtz_gui import HelmholtzControlSystem
from GUI_Helper_DualSense_Lib import KeyboardControlManager

class Mag:
    def __init__(self):self.calls=[];self.stops=0
    def f2(self,*args):self.calls.append(args)
    def stop(self):self.stops+=1

class KeyboardManagerValidationTests(unittest.TestCase):
    def test_invalid_values_stop_without_default_command(self):
        for amp,hz in [('5wasd','15'),('2','15wasd'),('nan','15'),('2','inf')]:
            with self.subTest(amp=amp,hz=hz):
                mag=Mag();manager=KeyboardControlManager(mag)
                result=manager.start_or_toggle_command('w',amp,hz)
                self.assertEqual(result['action'],'error')
                self.assertEqual(mag.calls,[]);self.assertEqual(mag.stops,1)
                self.assertIsNone(manager.active_key)
    def test_valid_values_are_used_exactly(self):
        mag=Mag();manager=KeyboardControlManager(mag)
        manager.start_or_toggle_command('w','2.75','15')
        self.assertEqual(mag.calls[-1][-2:],(2.75,15))

class KeyboardFocusTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app=HelmholtzControlSystem()
        cls.app.after_cancel(cls.app._startup_maximize)
        cls.app.state('normal');cls.app.update()
    @classmethod
    def tearDownClass(cls):
        for task in cls.app.tk.call('after','info'):cls.app.tk.call('after','cancel',task)
        cls.app.destroy()
    def setUp(self):
        app=self.app
        app.select_layout('Microscope Mount');app.tabview.set('Keyboard')
        app.keyboard_control.active_key=None;app.keyboard_adjust_active.clear();app._keyboard_down.clear()
        self.commands=[];app.mag._send=self.commands.append
        app.set_entry(app.entry_kb_hz,'15');app.set_entry(app.entry_kb_amp,'2.75')
        app.commit_keyboard_values();app.focus_force();app.update()
        self.commands.clear()
    def test_inner_entry_is_recognized_as_text_editor(self):
        self.assertTrue(self.app.is_text_editor(self.app.entry_kb_hz._entry))
    def test_wasd_does_not_type_or_move_while_editing(self):
        app=self.app;inner=app.entry_kb_hz._entry
        inner.focus_force();app.update()
        for key in 'wasdzxtypo':
            inner.event_generate('<KeyPress>',keysym=key);inner.event_generate('<KeyRelease>',keysym=key)
        app.update()
        self.assertEqual(app.entry_kb_hz.get(),'15')
        self.assertFalse(any(c.startswith(('f2 ','f2c ')) for c in self.commands))
    def test_click_outside_releases_focus_and_uses_entered_values(self):
        app=self.app;app.entry_kb_hz._entry.focus_force();app.update()
        app.kb_status_frame.event_generate('<Button-1>',x=5,y=5);app.update()
        self.assertIs(app.focus_get(),app)
        app.event_generate('<KeyPress>',keysym='w');app.event_generate('<KeyRelease>',keysym='w');app.update()
        sent=[c for c in self.commands if c.startswith(('f2 ','f2c '))]
        self.assertEqual(len(sent),1)
        parts=sent[-1].split();self.assertEqual(float(parts[4]),2.75);self.assertEqual(float(parts[5]),15)
        self.assertEqual(app.entry_kb_hz.get(),'15');self.assertEqual(app.entry_kb_amp.get(),'2.75')
    def test_enter_commits_and_restores_driving_focus(self):
        app=self.app;inner=app.entry_kb_amp._entry
        inner.focus_force();app.update()
        inner.event_generate('<Return>');app.update()
        self.assertIs(app.focus_get(),app)
        self.assertEqual(app.entry_kb_amp.get(),'2.75')
    def test_enter_updates_running_frequency_without_stop_or_toggle(self):
        app=self.app;app.set_entry(app.entry_kb_hz,'10');app.commit_keyboard_values()
        app.start_keyboard_command('w');self.commands.clear()
        app.entry_kb_hz._entry.focus_force();app.update();app.set_entry(app.entry_kb_hz,'15')
        app.entry_kb_hz._entry.event_generate('<Return>');app.entry_kb_hz._entry.event_generate('<KeyRelease>',keysym='Return');app.update()
        self.assertEqual(app.keyboard_control.active_key,'w')
        self.assertNotIn('stop',self.commands)
        sent=[c for c in self.commands if c.startswith(('f2 ','f2c '))]
        self.assertEqual(len(sent),1);self.assertEqual(float(sent[0].split()[5]),15)
    def test_enter_updates_running_strength_without_stop(self):
        app=self.app;app.start_keyboard_command('z');self.commands.clear()
        app.entry_kb_amp._entry.focus_force();app.update();app.set_entry(app.entry_kb_amp,'3.25')
        app.entry_kb_amp._entry.event_generate('<Return>');app.entry_kb_amp._entry.event_generate('<KeyRelease>',keysym='Return');app.update()
        self.assertEqual(app.keyboard_control.active_key,'z');self.assertNotIn('stop',self.commands)
        sent=[c for c in self.commands if c.startswith(('f2 ','f2c '))]
        self.assertEqual(float(sent[-1].split()[4]),3.25)
    def test_windows_num_lock_does_not_block_movement_keys(self):
        app=self.app
        for key in 'wasdzx':
            with self.subTest(key=key):
                self.commands.clear();app.keyboard_control.active_key=None
                event=SimpleNamespace(keysym=key,state=0x8)
                app.on_key_press(event);app.on_key_release(event)
                self.assertEqual(app.keyboard_control.active_key,key)
                self.assertTrue(any(c.startswith(('f2 ','f2c ')) for c in self.commands))
    def test_control_and_windows_alt_shortcuts_do_not_actuate(self):
        app=self.app
        for state in (0x4,0x20000):
            app.on_key_press(SimpleNamespace(keysym='w',state=state))
        self.assertEqual(self.commands,[])
    def test_enter_while_stopped_does_not_pick_a_direction(self):
        self.app.finish_keyboard_edit()
        self.assertIsNone(self.app.keyboard_control.active_key)
        self.assertEqual(self.commands,[])

    def test_empty_field_restores_previous_value_without_ten_five_fallback(self):
        app=self.app;app.set_entry(app.entry_kb_hz,'')
        self.assertFalse(app.commit_keyboard_values())
        self.assertEqual(app.entry_kb_hz.get(),'15')
        self.assertEqual(app.entry_kb_amp.get(),'2.75')
        self.assertEqual(self.commands,[])
    def test_space_stops_while_editing_without_inserting_text(self):
        app=self.app;inner=app.entry_kb_hz._entry
        inner.focus_force();app.update()
        inner.event_generate('<space>');app.update()
        self.assertIn('stop',self.commands);self.assertEqual(app.entry_kb_hz.get(),'15')
    def test_switching_tabs_does_not_leave_focus_in_a_hidden_editor(self):
        app=self.app;app.tabview.set('Basic')
        app.entry_amp._entry.focus_force();app.update()
        previous=app.entry_amp.get()
        app.tabview._segmented_button_callback('Keyboard');app.update()
        self.assertIs(app.focus_get(),app)
        app.event_generate('<KeyPress>',keysym='w');app.event_generate('<KeyRelease>',keysym='w');app.update()
        self.assertEqual(app.entry_amp.get(),previous)
        self.assertTrue(any(c.startswith(('f2 ','f2c ')) for c in self.commands))
    def test_key_repeat_does_not_toggle_motion_repeatedly(self):
        app=self.app;event=SimpleNamespace(keysym='w',state=0)
        for _ in range(4):app.on_key_press(event)
        sent=[c for c in self.commands if c.startswith(('f2 ','f2c '))]
        self.assertEqual(len(sent),1);self.assertEqual(app.keyboard_control.active_key,'w')
        app.on_key_release(event);app.on_key_press(event)
        self.assertIsNone(app.keyboard_control.active_key)
    def test_helmholtz_values_and_focus_are_independent_of_original_mode(self):
        app=self.app;app.select_layout('Helmholtz (0-50 Hz)')
        app.set_entry(app.entry_kb_hz,'0.7');app.set_entry(app.entry_kb_amp,'1.3');app.commit_keyboard_values()
        app.entry_kb_hz._entry.focus_force();app.update()
        app.kb_status_frame.event_generate('<Button-1>',x=4,y=4);app.update()
        self.assertIs(app.focus_get(),app)
        self.assertEqual(app.entry_kb_hz.get(),'0.7')
        app.select_layout('Microscope Mount')
        self.assertEqual(app.entry_kb_hz.get(),'15')
        self.assertEqual(app.entry_kb_amp.get(),'2.75')

if __name__=='__main__':unittest.main(verbosity=2)
