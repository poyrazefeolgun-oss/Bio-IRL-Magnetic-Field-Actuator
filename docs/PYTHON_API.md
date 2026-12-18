# Magnetic control for Python

Use Python 3.10 or later. The headless library needs pyserial. The GUI, gamepad libraries and PyInstaller are optional for scripts.

From a checkout, install with `python -m pip install .`. If you downloaded the wheel from Releases, run `python -m pip install magnetic_actuation-1.0.0-py3-none-any.whl` in its directory.

## First experiment

Run `python examples/inspect_presets.py` to see serial ports and calibrated limits without opening a port. Close the GUI before using the same Teensy. Connecting clears output and requests drivers OFF, so it will interrupt another experiment.

```python
from magnetic_control import Controller, list_ports

print(list_ports())
with Controller("COM7", "helmholtz") as lab:
    print(lab.axis_limits())
    sample = lab.read_field()
    print(sample["bx_mT"], sample["by_mT"], sample["bz_mT"])
```

Replace COM7 with your port. Check the physical wiring and sensor orientation first. The library cannot detect wiring automatically.

| Mode | MD1 | MD2 | MD3 | MD4 | MD5 | Per-driver command limits in A |
|---|---|---|---|---|---|---|
| `microscope` | +X | −X | +Y | −Y | Z | 10 each |
| `helmholtz` | parallel X pair | +Y | −Y | +Z | −Z | 10, 8, 8, 8, 8 |
| `custom` bundled X-biased | Z pair | +Y | −Y | +X | −X | 10 each |

Current is total at each driver. A paired load shares that current. Limits and field values are model predictions. TMAG measures magnetic field. The controller has no per-driver current readback.

## Sessions and calibration

- `list_ports()` returns a list of serial device names. An empty list means no ports were found.
- `Controller(port, mode, *, profile=None, wiring=None)` loads a preset offline. Supply a GUI-exported Helmholtz JSON as a path to override it. Microscope Mount automatically uses its bundled static factors and dynamic CSV.
- `axis_limits()` returns a dictionary keyed by x, y and z in mT for single-axis static commands. Rotation limits depend on the plane and waveform.
- `connect()` opens the port and initializes calibration with drivers off. `close()` attempts to stop, disable, close CSV and release the port. Using a with block handles both, including Python exceptions.
- `enable()` clears old commands and requests driver enable. `enabled()` queries the Teensy's enable signal and returns a boolean. `disable()` stops and requests disable. `stop()` alone leaves the enable state unchanged.

For a different custom wiring, calibrate it in the GUI and supply its actual MD1 through MD5 assignments. They must match the JSON. A script does not inherit the GUI's most recent local settings.

```python
lab = Controller("COM7", "custom", profile="measured.json",
                 wiring=("Z pair", "+Y", "-Y", "+X", "-X"))
```

## Actuation

Commands return immediately and persist until replaced or stopped. Use one controlling thread. A rejected command may leave the previous output running. Let errors exit the with block or explicitly disable in a finally block. A lost USB connection or killed process can prevent cleanup. A software stop cannot confirm physical shutdown.

```python
import time
from magnetic_control import Controller

with Controller("COM7", "custom") as lab:
    lab.enable()
    lab.static_field((1, 0, 0), 0.5)   # +X, 0.5 mT
    time.sleep(1)
    lab.rotate((0, 0, 1), 0.5, 0.2)   # XY plane, one turn in 5 s
    time.sleep(5)
    lab.stop()
    lab.oscillate("x", 0.5, 1, square=True)
    time.sleep(2)
    lab.disable()
```

| Call | Meaning |
|---|---|
| `static_field(direction, peak_mt)` | Signed XYZ direction, normalized internally. Use a positive magnitude in mT. |
| `rotate(axis, peak_mt, hz, square=False)` | XYZ normal to the rotation plane. Negative Hz reverses rotation. Magnitude of frequency from 0.001 to 50 Hz for Helmholtz or 500 Hz for Microscope Mount. Square uses the specified peak on each of two perpendicular components. |
| `oscillate(axis, peak_mt, hz, square=False)` | Helmholtz only. Bipolar sine or square along x, y or z at 0.01–50 Hz. |
| `driver_current(driver, amps)` | Direct signed current command for MD number 1–5. Bypasses field calibration. Use only for individual driver diagnostics. |

Helmholtz waveforms are timed on the PC. Scheduling and serial latency affect waveform fidelity. Microscope Mount rotates in firmware. Its Python rotation check conservatively bounds every axis using the weakest component, including dynamic multipliers for sinusoidal commands. Commands return None. Successful writes do not confirm measured field strength.

## TMAG and CSV

- `read_field(raw=False, timeout=1.0)` waits for a new timestamp and returns a dictionary. Timeout is in seconds. Set raw=True for sensor axes. Both frames use mT.
- `history(raw=False)` returns a list of decimated samples for plotting. Use CSV for full-rate recording of received samples.
- `set_tmag(False)` pauses PC acquisition, clears history and ends logging. The Teensy continues sampling. `set_tmag(True)` resumes acquisition. Start a new CSV separately.
- `start_csv(path)` opens a new file and returns its Path. Use an existing parent directory and a new filename. Starting another file closes the previous log.
- `stop_csv()` closes the file and returns its Path or None.

| Sample key | Meaning |
|---|---|
| timestamp_us, t_s | Device timestamp in microseconds and elapsed seconds from the first sample |
| bx_mT, by_mT, bz_mT, mag_mT | Components in the selected frame and vector magnitude |
| sensor_x_mT, sensor_y_mT, sensor_z_mT | Original sensor components included in mapped samples |
| sample_rate_hz, bad_packets | Estimated stream rate and invalid packet count |

The bundled Helmholtz profiles map coil XYZ to sensor +Y, −X, −Z. Microscope Mount uses +Y, −Z, −X. Both coordinate frames are written to CSV.

## Troubleshooting

Invalid inputs or incompatible wiring raise ValueError. Enabling is required before field commands. Connection and serial failures can raise OSError, driver acknowledgement mismatches raise RuntimeError, and missing samples or acknowledgements raise TimeoutError. Check the cable, port ownership and selected calibration before reconnecting.

Run `python -m unittest test_magnetic_control -v` for headless simulated checks. The GUI suite also requires Tk and a desktop.

