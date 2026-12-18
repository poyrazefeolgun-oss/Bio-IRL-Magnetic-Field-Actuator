"""Print calibrated limits without connecting to a device."""
from magnetic_control import Controller, list_ports

print("Available serial ports", list_ports())
for mode in ("microscope", "helmholtz", "custom"):
    lab = Controller(None, mode)
    print(mode, {axis: round(mt, 3) for axis, mt in lab.axis_limits().items()}, "mT")

