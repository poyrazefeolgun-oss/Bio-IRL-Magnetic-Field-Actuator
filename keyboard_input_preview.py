"""Development preview for native Windows input. Transport is disabled."""
import json
from pathlib import Path
from helmholtz_gui import HelmholtzControlSystem

log=Path('build/native-keyboard-input.jsonl')
log.write_text('')
def record(kind,**values):
    with log.open('a') as stream:stream.write(json.dumps(dict(kind=kind,**values))+'\n')
app=HelmholtzControlSystem()
app.mag._send=lambda command:record('command',text=command)
app.mag.connect=lambda port:False
app.btn_connect.configure(state='disabled');app.btn_drivers_on.configure(state='disabled')
app.select_layout('Microscope Mount');app.tabview.set('Keyboard')
app.set_entry(app.entry_kb_hz,'10');app.set_entry(app.entry_kb_amp,'5')
app.commit_keyboard_values();app.keyboard_tab_changed()
app.title('Keyboard live-input check (hardware disabled)')
app.bind('<KeyPress>',lambda event:record('key',key=event.keysym,state=event.state),add='+')
app.mainloop()
