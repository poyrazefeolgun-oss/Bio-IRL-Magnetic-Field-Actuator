"""Headless Teensy controller. See docs/PYTHON_API.md for wiring and examples."""
import math
import time
from pathlib import Path

from serial.tools.list_ports import comports
from GUI_Helper_DualSense_Lib import DEFAULT_CALIBRATION
from helmholtz_backend import LayoutController
from helmholtz_profile import CHANNELS, CUSTOM_LAYOUT, HELMHOLTZ_MAX_HZ, HelmholtzProfile

_ASSETS = Path(__file__).with_name("assets")
if not (_ASSETS / "helmholtz.json").is_file():
    import magnetic_presets
    _ASSETS = Path(magnetic_presets.__file__).parent

_MODES = {"microscope": "legacy", "helmholtz": "helmholtz", "custom": CUSTOM_LAYOUT}


def list_ports():
    """Return available serial device names as strings, or an empty list."""
    return [port.device for port in comports()]


def _unit(vector):
    x, y, z = map(float, vector)
    length = math.hypot(x, y, z)
    if not math.isfinite(length) or not length:
        raise ValueError("Use a finite, nonzero XYZ vector.")
    return (x / length, y / length, z / length)


def _peak(value, limit):
    value = float(value)
    if not 0 < value <= limit:
        raise ValueError(f"Peak must be positive and at most {limit:g} mT.")
    return value


class _Transport(LayoutController):
    """Raise serial errors in scripts instead of using GUI virtual sends."""

    def _send(self, command):
        with self._write_lock:
            if not self.is_connected():
                raise ConnectionError("Teensy disconnected.")
            data = (command.strip() + "\r\n").encode("ascii")
            if self.ser.write(data) != len(data):
                raise IOError("Incomplete Teensy command.")
            self.ser.flush()


class Controller:
    """One serial session. Use with Controller(port, mode) as lab for cleanup."""

    def __init__(self, port, mode, *, profile=None, wiring=None):
        """Choose microscope, helmholtz or custom. Optional JSON and MD1–5 loads."""
        if mode not in _MODES:
            raise ValueError(f"Choose one of {tuple(_MODES)}.")
        self._port = port
        self._device = d = _Transport()
        d.layout = _MODES[mode]
        if mode != "custom" and wiring is not None:
            raise ValueError("Only custom mode accepts wiring.")
        if mode == "microscope":
            if profile is not None:
                raise ValueError("Microscope mode uses its bundled CSV.")
            d.load_dynamic_calibration_profile(_ASSETS / "default_dynamic_calibration_profile.csv")
        else:
            model = HelmholtzProfile.load(Path(profile) if profile else _ASSETS / (d.layout + ".json"))
            if mode == "custom":
                if profile and wiring is None:
                    raise ValueError("Supply the five physical loads for a custom JSON.")
                d.set_custom_driver_loads(model.driver_loads if wiring is None else wiring)
            d.apply_profile(model)

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()

    def connect(self):
        """Open the port, stop output, verify drivers OFF and apply calibration."""
        d = self._device
        if d.is_connected():
            raise RuntimeError("Already connected.")
        if not d.connect(self._port):
            raise ConnectionError(d.connection_error)
        try:
            if d.layout == "legacy":
                d.set_calibration(**{k: float(v) for k, v in DEFAULT_CALIBRATION.items()})
        except Exception:
            d.disconnect()
            raise

    def close(self):
        """Attempt stop and acknowledged disable, then release serial and CSV."""
        try:
            if self._device.is_connected():
                self.disable()
        finally:
            self._device.disconnect()

    def _connected(self):
        if not self._device.is_connected() or not self._device.layout_ready:
            raise ConnectionError("Connect first.")
        return self._device

    def _armed(self):
        d = self._connected()
        if d.driver_error or not d.are_drivers_enabled():
            raise RuntimeError("Enable drivers before actuation.")
        return d

    def enable(self):
        """Clear previous commands, then request and verify driver enable."""
        d = self._connected()
        d.stop()
        d.drivers_on()

    def disable(self):
        """Stop output and request driver disable even if stop fails."""
        d = self._connected()
        try:
            d.stop()
        finally:
            d.drivers_off()

    def enabled(self):
        """Query the Teensy enable signal as a bool. This does not measure current."""
        return self._connected().drivers_status()

    def stop(self):
        """Cancel the waveform and zero output. Driver enable stays unchanged."""
        self._connected().stop()

    def axis_limits(self):
        """Return calibrated static X/Y/Z limits in mT as a dict, even offline."""
        if self._device.layout == "legacy":
            return dict(zip("xyz", self._legacy_limits()))
        return self._device.get_helm_axis_limits()

    def _legacy_limits(self):
        factors = [round(float(v), 3) for v in DEFAULT_CALIBRATION.values()]
        return [10 / max(factors[:2]), 10 / max(factors[2:4]), 10 / factors[4]]

    def static_field(self, direction, peak_mt):
        """Hold a positive magnitude in mT along a signed XYZ direction."""
        d = self._armed()
        unit = _unit(direction)
        limit = d.get_helm_field_limit(unit)
        if limit is None:
            limit = min(cap / abs(v) for cap, v in zip(self._legacy_limits(), unit) if v)
        d.f1(*unit, _peak(peak_mt, limit))

    def rotate(self, axis, peak_mt, hz, *, square=False):
        """Rotate perpendicular to XYZ. Negative Hz reverses direction."""
        d = self._armed()
        unit = _unit(axis)
        hz = float(hz)
        maximum = 500 if d.layout == "legacy" else HELMHOLTZ_MAX_HZ
        if not .001 <= abs(hz) <= maximum:
            raise ValueError(f"Use a nonzero frequency of 0.001–{maximum:g} Hz in magnitude.")
        limit = d.get_helm_field_limit(unit, rotating=True, square=square)
        if limit is None:
            # Bound all components for any plane, including both square components.
            if square:
                limit = min(self._legacy_limits()) / math.sqrt(2)
            else:
                correction = d.get_dynamic_calibration_profile().interpolate(hz)
                limit = min(cap / correction[a + "_command_multiplier"]
                            for a, cap in zip("xyz", self._legacy_limits()))
        command = d.f3 if square else d.f2
        command(*unit, _peak(peak_mt, limit), hz)

    def oscillate(self, axis, peak_mt, hz, *, square=False):
        """Helmholtz only. Bipolar sine or square on x, y or z, 0.01–50 Hz."""
        self._armed().axis_wave(axis.lower(), peak_mt, hz, square=square)

    def driver_current(self, driver, amps):
        """Command one MD number (1–5) in signed total amps, bypassing field mapping."""
        if type(driver) is not int or not 1 <= driver <= 5:
            raise ValueError("Driver must be an integer from 1 to 5.")
        self._armed().single_coil_amps(CHANNELS[driver - 1], amps)

    def set_tmag(self, enabled):
        """Pause/resume host acquisition. Pausing clears history and closes CSV."""
        self._connected().set_tmag_enabled(enabled)

    def read_field(self, *, raw=False, timeout=1.0):
        """Wait for a new sample dict in coil axes, or sensor axes with raw=True."""
        d = self._connected()
        d.require_tmag()
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("Use a positive finite timeout in seconds.")
        deadline = time.monotonic() + timeout
        previous = d.get_latest_field()["timestamp_us"]
        while time.monotonic() < deadline:
            sample = self._connected().get_latest_field()
            if sample["timestamp_us"] != previous:
                return sample if raw else d.sensor_to_coil_field(sample)
            time.sleep(.001)
        raise TimeoutError("No new TMAG sample.")

    def history(self, *, raw=False):
        """Return a snapshot list of decimated samples in coil or raw sensor axes."""
        d = self._connected()
        with d._sample_lock:
            return d.get_field_history() if raw else d.get_coil_field_history()

    def start_csv(self, path):
        """Start full-rate dual-frame CSV logging to a new file. Return its Path."""
        d = self._connected()
        d.require_tmag()
        path = Path(path)
        if path.exists():
            raise FileExistsError(path)
        return d.start_csv_log(path)

    def stop_csv(self):
        """Close the active recording and return its path, or None if idle."""
        return self._device.stop_csv_log()

