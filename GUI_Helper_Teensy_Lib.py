import csv
import math
import queue
import struct
import threading
import time
from collections import deque
from pathlib import Path

import serial
import serial.tools.list_ports


class DynamicCalibrationProfile:
    """Frequency-dependent sinusoidal component correction exported by the analyzer."""

    REQUIRED_COLUMNS = {
        "profile_version",
        "waveform",
        "frequency_hz",
        "x_command_multiplier",
        "x_phase_advance_deg",
        "x_max_output_mT",
        "y_command_multiplier",
        "y_phase_advance_deg",
        "y_max_output_mT",
        "z_command_multiplier",
        "z_phase_advance_deg",
        "z_max_output_mT",
        "rotation_about_x_max_mT",
        "rotation_about_y_max_mT",
        "rotation_about_z_max_mT",
        "cal_xP_A_per_mT",
        "cal_xM_A_per_mT",
        "cal_yP_A_per_mT",
        "cal_yM_A_per_mT",
        "cal_z_A_per_mT",
    }
    NUMERIC_COLUMNS = tuple(REQUIRED_COLUMNS - {"profile_version", "waveform"})

    def __init__(self, path, rows):
        self.path = str(path)
        self.rows = rows
        self.min_frequency_hz = rows[0]["frequency_hz"]
        self.max_frequency_hz = rows[-1]["frequency_hz"]
        self.static_calibration = {
            "xP": rows[0]["cal_xP_A_per_mT"],
            "xM": rows[0]["cal_xM_A_per_mT"],
            "yP": rows[0]["cal_yP_A_per_mT"],
            "yM": rows[0]["cal_yM_A_per_mT"],
            "z": rows[0]["cal_z_A_per_mT"],
        }

    @classmethod
    def from_csv(cls, path):
        source = Path(path)
        with source.open(newline="") as csv_file:
            reader = csv.DictReader(csv_file)
            missing = cls.REQUIRED_COLUMNS - set(reader.fieldnames or [])
            if missing:
                raise ValueError(
                    "Dynamic calibration CSV is missing columns: "
                    + ", ".join(sorted(missing))
                )

            rows = []
            for row_number, raw in enumerate(reader, start=2):
                if raw["waveform"].strip().lower() != "sinusoid":
                    raise ValueError("Dynamic calibration profiles must use sinusoid data.")
                try:
                    row = {
                        key: float(raw[key])
                        for key in cls.NUMERIC_COLUMNS
                    }
                except (TypeError, ValueError) as exc:
                    raise ValueError(f"Invalid numeric value in CSV row {row_number}.") from exc
                if not all(math.isfinite(value) for value in row.values()):
                    raise ValueError(f"Non-finite value in CSV row {row_number}.")
                if row["frequency_hz"] < 0:
                    raise ValueError("Profile frequencies cannot be negative.")
                for axis in ("x", "y", "z"):
                    if row[f"{axis}_command_multiplier"] <= 0 or row[f"{axis}_max_output_mT"] <= 0:
                        raise ValueError(f"Invalid {axis.upper()} correction in CSV row {row_number}.")
                row["waveform"] = "sinusoid"
                rows.append(row)

        if len(rows) < 2:
            raise ValueError("Dynamic calibration CSV must contain at least two frequency rows.")
        rows.sort(key=lambda row: row["frequency_hz"])
        frequencies = [row["frequency_hz"] for row in rows]
        if len(set(frequencies)) != len(frequencies):
            raise ValueError("Dynamic calibration CSV contains duplicate frequencies.")
        return cls(source, rows)

    def matches_static_calibration(self, calibration, tolerance=1e-5):
        try:
            return all(
                abs(float(calibration[key]) - self.static_calibration[key]) <= tolerance
                for key in ("xP", "xM", "yP", "yM", "z")
            )
        except (KeyError, TypeError, ValueError):
            return False

    @staticmethod
    def _phase_interpolate(first, second, fraction):
        delta = (second - first + 180.0) % 360.0 - 180.0
        return first + fraction * delta

    def interpolate(self, frequency_hz):
        frequency_hz = abs(float(frequency_hz))
        if not math.isfinite(frequency_hz):
            raise ValueError("Frequency must be finite.")
        if frequency_hz <= self.rows[0]["frequency_hz"]:
            output = dict(self.rows[0])
        elif frequency_hz >= self.rows[-1]["frequency_hz"]:
            output = dict(self.rows[-1])
        else:
            lower = self.rows[0]
            upper = self.rows[-1]
            for index in range(1, len(self.rows)):
                if self.rows[index]["frequency_hz"] >= frequency_hz:
                    lower = self.rows[index - 1]
                    upper = self.rows[index]
                    break
            span = upper["frequency_hz"] - lower["frequency_hz"]
            fraction = (frequency_hz - lower["frequency_hz"]) / span
            output = {"frequency_hz": frequency_hz, "waveform": "sinusoid"}
            for key in self.NUMERIC_COLUMNS:
                if key == "frequency_hz":
                    continue
                if key.endswith("_phase_advance_deg"):
                    output[key] = self._phase_interpolate(lower[key], upper[key], fraction)
                else:
                    output[key] = lower[key] + fraction * (upper[key] - lower[key])
        output["requested_frequency_hz"] = frequency_hz
        output["within_profile_range"] = frequency_hz <= self.max_frequency_hz
        return output


class MagneticControllerLib:
    """
    Serial backend for the Teensy 4.1 combined controller.

    Supports:
      - field commands: stop, cal, f1, f2, compensated f2c, f3
      - manual ESCON enable commands: drivers on, drivers off
      - continuous binary TMAG5170 packets from Teensy
      - CSV logging of live B-field data
    """

    # Teensy TMAG packet format:
    # AA 55 | uint32 timestamp_us | int16 rawX rawY rawZ | uint8 checksum
    PACKET_SIZE = 13
    HEADER_0 = 0xAA
    HEADER_1 = 0x55
    MAX_ASCII_LINE_BYTES = 768

    # TMAG5170A1 range currently configured in Teensy code: +/-50 mT
    BR_MTESLA = 50.0
    RAW_FULL_SCALE = 32768.0

    def __init__(self):
        self.ser = None
        self.baud_rate = 2_000_000
        self.port = None
        self.connection_error = ''

        # Reader thread state
        self._reader_thread = None
        self._reader_stop = threading.Event()
        self._write_lock = threading.Lock()
        self._field_lock = threading.Lock()
        self._log_lock = threading.RLock()  # Starting another log closes the previous one.
        self._rx_buffer = bytearray()
        self._ascii_rx = bytearray()
        self._ack_queue = queue.Queue()
        self._diag_queue = queue.Queue()

        self._first_timestamp_us = None
        self._sample_count_window = 0
        self._last_rate_time = time.perf_counter()
        self._sample_rate_hz = 0.0
        self._bad_packets = 0

        self._latest_field = {
            "timestamp_us": 0,
            "t_s": 0.0,
            "bx_mT": 0.0,
            "by_mT": 0.0,
            "bz_mT": 0.0,
            "mag_mT": 0.0,
            "sample_rate_hz": 0.0,
            "bad_packets": 0,
        }

        # Keep a short display history available for GUI plots if needed later.
        self.history_seconds = 5.0
        self.display_sample_hz = 500
        self._display_decimate_counter = 0
        self._history_maxlen = int(self.history_seconds * self.display_sample_hz * 2)
        self._history = deque(maxlen=self._history_maxlen)

        # CSV logging state
        self._csv_file = None
        self._csv_writer = None
        self._csv_path = None

        # Manual ESCON enable state tracked by GUI/backend.
        # The Teensy is the actual source of truth; this variable reflects
        # the latest command sent from this Python process.
        self._drivers_enabled = False
        self._dynamic_calibration_profile = None

        # Axis remap from the physical TMAG sensor axes to your coil/system axes.
        # Current known mapping:
        #   Sensor X = Coil Z
        #   Sensor Y = Coil X
        #   Sensor Z = Coil Y
        # Sign defaults are based on the 2026-05-22 smoke calibration:
        #   +X measured as +X, +Y measured as -Y, +Z measured as -Z.
        # Flip any sign below if a measured axis is reversed during testing.
        self.axis_sign_x = 1.0
        self.axis_sign_y = -1.0
        self.axis_sign_z = -1.0

    # ============================================================
    # CONNECTION MANAGEMENT API
    # ============================================================
    def get_ports(self):
        """Returns a list of available COM ports."""
        ports = [p.device for p in serial.tools.list_ports.comports()]
        return ports if ports else ["No Ports"]

    def set_baud_rate(self, baud_rate):
        """Changes the baud rate. Requires reconnecting if already connected."""
        self.baud_rate = int(baud_rate)
        print(f"Baud rate set to {self.baud_rate}.")

    def connect(self, port):
        """Connects to the specified COM port and starts the TMAG reader thread."""
        self.connection_error = ''
        if self.ser and self.ser.is_open:
            self.disconnect()

        try:
            self.ser = serial.Serial()
            self.ser.port = port
            self.ser.baudrate = self.baud_rate
            self.ser.timeout = 0.02
            self.ser.write_timeout = 0.2
            self.ser.open()

            # Windows/Teensy reset handling.
            self.ser.setDTR(False)
            self.ser.setRTS(False)
            time.sleep(0.1)
            self.ser.setDTR(True)
            self.ser.setRTS(True)

            self.port = port

            # Allow Teensy time to reboot after USB serial opens.
            time.sleep(1.5)
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()

            self._reset_stream_state()
            self._reader_stop.clear()
            self._reader_thread = threading.Thread(
                target=self._reader_loop,
                name="TMAGSerialReader",
                daemon=True,
            )
            self._reader_thread.start()

            self._drivers_enabled = False

            print(f"Connected to {port} at {self.baud_rate} baud.")
            return True

        except Exception as e:
            self.connection_error = str(e)
            print(f"Connection failed: {e}")
            try:
                if self.ser:
                    self.ser.close()
            except Exception:
                pass
            self.ser = None
            self.port = None
            return False

    def disconnect(self):
        """Stops the field, closes CSV logging, stops reader thread, and closes serial."""
        if self.ser and self.ser.is_open:
            try:
                self.stop()
            except Exception:
                pass

            # For safety, disable the ESCON drivers when the GUI disconnects.
            # This does not happen during normal f1/f2/f3/stop commands; it is only
            # a shutdown/disconnect behavior.
            try:
                self.drivers_off()
            except Exception:
                pass

        try:
            self.stop_csv_log()
        except Exception:
            pass

        self._reader_stop.set()

        if self._reader_thread and self._reader_thread.is_alive():
            self._reader_thread.join(timeout=1.0)

        if self.ser:
            try:
                if self.ser.is_open:
                    self.ser.close()
            except Exception:
                pass

        print("Disconnected.")
        self.ser = None
        self.port = None
        self._reader_thread = None
        self._drivers_enabled = False

    def is_connected(self):
        return self.ser is not None and self.ser.is_open

    def _send(self, command):
        """Internal method to send ASCII commands to the Teensy."""
        if self.is_connected():
            try:
                with self._write_lock:
                    self.ser.write((command.strip() + "\r\n").encode("ascii"))
                    self.ser.flush()
            except serial.SerialException as e:
                print(f"Serial Error Caught! The device dropped connection: {e}")
                self.disconnect()
            except Exception as e:
                print(f"Serial send failed: {e}")
        else:
            print(f"Warning: Not connected. Virtual Send -> {command}")

    # ============================================================
    # TMAG STREAM / CSV LOGGING
    # ============================================================
    def _reset_stream_state(self):
        self._rx_buffer.clear()
        self._ascii_rx.clear()
        while True:
            try:
                self._ack_queue.get_nowait()
            except queue.Empty:
                break
        while True:
            try:
                self._diag_queue.get_nowait()
            except queue.Empty:
                break

        self._first_timestamp_us = None
        self._sample_count_window = 0
        self._last_rate_time = time.perf_counter()
        self._sample_rate_hz = 0.0
        self._bad_packets = 0
        self._display_decimate_counter = 0
        self._history.clear()

        with self._field_lock:
            self._latest_field = {
                "timestamp_us": 0,
                "t_s": 0.0,
                "bx_mT": 0.0,
                "by_mT": 0.0,
                "bz_mT": 0.0,
                "mag_mT": 0.0,
                "sample_rate_hz": 0.0,
                "bad_packets": 0,
            }

    def _reader_loop(self):
        while not self._reader_stop.is_set():
            try:
                if not self.ser or not self.ser.is_open:
                    break

                chunk = self.ser.read(4096)
                if not chunk:
                    continue

                self._rx_buffer.extend(chunk)
                self._parse_rx_buffer()

            except serial.SerialException as e:
                print(f"Serial reader error: {e}")
                break
            except Exception as e:
                print(f"TMAG reader error: {e}")
                time.sleep(0.01)

    def _parse_rx_buffer(self):
        while len(self._rx_buffer) >= self.PACKET_SIZE:
            # Find binary packet header and discard any ASCII/debug text before it.
            if self._rx_buffer[0] != self.HEADER_0 or self._rx_buffer[1] != self.HEADER_1:
                idx = self._rx_buffer.find(bytes([self.HEADER_0, self.HEADER_1]))
                if idx == -1:
                    # Keep the last possible leading header byte.
                    if self._rx_buffer and self._rx_buffer[-1] == self.HEADER_0:
                        self._handle_ascii_bytes(self._rx_buffer[:-1])
                        self._rx_buffer[:] = self._rx_buffer[-1:]
                    else:
                        self._handle_ascii_bytes(self._rx_buffer)
                        self._rx_buffer.clear()
                    break

                self._handle_ascii_bytes(self._rx_buffer[:idx])
                del self._rx_buffer[:idx]

            if len(self._rx_buffer) < self.PACKET_SIZE:
                break

            packet = bytes(self._rx_buffer[:self.PACKET_SIZE])
            del self._rx_buffer[:self.PACKET_SIZE]

            if not self._checksum_ok(packet):
                self._bad_packets += 1
                continue

            timestamp_us, raw_x, raw_y, raw_z = struct.unpack_from("<Ihhh", packet, 2)
            self._handle_sample(timestamp_us, raw_x, raw_y, raw_z)

    def _handle_ascii_bytes(self, data):
        if not data:
            return

        for b in data:
            if b in (10, 13):
                if self._ascii_rx:
                    line = self._ascii_rx.decode("ascii", errors="ignore").strip()
                    self._ascii_rx.clear()
                    self._handle_ascii_line(line)
            elif 32 <= b <= 126:
                if len(self._ascii_rx) < self.MAX_ASCII_LINE_BYTES:
                    self._ascii_rx.append(b)
                else:
                    self._ascii_rx.clear()

    def _handle_ascii_line(self, line):
        if not line:
            return

        if line.startswith("ACK_DRIVERS"):
            parts = line.split()
            if len(parts) >= 2:
                enabled = parts[1] in ("1", "ON", "on", "true", "True")
                self._ack_queue.put(("drivers", enabled, line))
            return

        if line.startswith("DIAG_RESET"):
            self._diag_queue.put(({"reset": True}, line))
            return

        if line.startswith("DIAG"):
            self._diag_queue.put((self._parse_key_value_line(line), line))

    def _parse_key_value_line(self, line):
        values = {}
        for token in line.split()[1:]:
            if "=" not in token:
                continue
            key, raw_value = token.split("=", 1)
            try:
                if "." in raw_value:
                    values[key] = float(raw_value)
                else:
                    values[key] = int(raw_value)
            except ValueError:
                values[key] = raw_value
        return values

    def _checksum_ok(self, packet):
        return (sum(packet[:12]) & 0xFF) == packet[12]

    def _raw_to_mT(self, raw):
        return (raw / self.RAW_FULL_SCALE) * self.BR_MTESLA

    def _handle_sample(self, timestamp_us, raw_x, raw_y, raw_z):
        if self._first_timestamp_us is None:
            self._first_timestamp_us = timestamp_us

        t_s = (timestamp_us - self._first_timestamp_us) / 1_000_000.0

        bx = self._raw_to_mT(raw_x)
        by = self._raw_to_mT(raw_y)
        bz = self._raw_to_mT(raw_z)
        bmag = math.sqrt(bx * bx + by * by + bz * bz)

        self._sample_count_window += 1
        now = time.perf_counter()
        elapsed = now - self._last_rate_time

        if elapsed >= 1.0:
            self._sample_rate_hz = self._sample_count_window / elapsed
            self._sample_count_window = 0
            self._last_rate_time = now

        field = {
            "timestamp_us": timestamp_us,
            "t_s": t_s,
            "bx_mT": bx,
            "by_mT": by,
            "bz_mT": bz,
            "mag_mT": bmag,
            "sample_rate_hz": self._sample_rate_hz,
            "bad_packets": self._bad_packets,
        }

        with self._field_lock:
            self._latest_field = field

        # Store decimated history for GUI plotting.
        self._display_decimate_counter += 1
        decimate_n = max(1, int((self._sample_rate_hz or 5000) / self.display_sample_hz))
        if self._display_decimate_counter >= decimate_n:
            self._display_decimate_counter = 0
            self._history.append(field.copy())

        self._write_csv_sample(field)

    def get_latest_field(self):
        with self._field_lock:
            return dict(self._latest_field)

    def get_field_history(self):
        return list(self._history)

    def sensor_to_coil_field(self, field):
        """
        Converts raw TMAG sensor axes into the coil/system axes.

        Mapping based on your note:
          Sensor X -> Coil Z
          Sensor Y -> Coil X
          Sensor Z -> Coil Y

        Returned keys use x/y/z as the coil/system coordinate frame.
        """
        sx = float(field.get("bx_mT", 0.0))
        sy = float(field.get("by_mT", 0.0))
        sz = float(field.get("bz_mT", 0.0))

        coil_x = self.axis_sign_x * sy
        coil_y = self.axis_sign_y * sz
        coil_z = self.axis_sign_z * sx
        mag = math.sqrt(coil_x * coil_x + coil_y * coil_y + coil_z * coil_z)

        mapped = dict(field)
        mapped.update({
            "sensor_x_mT": sx,
            "sensor_y_mT": sy,
            "sensor_z_mT": sz,
            "bx_mT": coil_x,
            "by_mT": coil_y,
            "bz_mT": coil_z,
            "mag_mT": mag,
        })
        return mapped

    def get_latest_coil_field(self):
        return self.sensor_to_coil_field(self.get_latest_field())

    def get_coil_field_history(self):
        return [self.sensor_to_coil_field(f) for f in list(self._history)]

    def set_axis_signs(self, x=1.0, y=1.0, z=1.0):
        self.axis_sign_x = 1.0 if float(x) >= 0 else -1.0
        self.axis_sign_y = 1.0 if float(y) >= 0 else -1.0
        self.axis_sign_z = 1.0 if float(z) >= 0 else -1.0

    def start_csv_log(self, path):
        with self._log_lock:
            if self._csv_file is not None:
                self.stop_csv_log()

            self._csv_path = path
            self._csv_file = open(path, "w", newline="", buffering=1024 * 1024)
            self._csv_writer = csv.writer(self._csv_file)
            self._csv_writer.writerow([
                "timestamp_us",
                "t_s",
                "CoilX_mT",
                "CoilY_mT",
                "CoilZ_mT",
                "CoilBmag_mT",
                "SensorX_mT",
                "SensorY_mT",
                "SensorZ_mT",
            ])

            print(f"Started CSV log: {path}")
            return path

    def stop_csv_log(self):
        with self._log_lock:
            path = self._csv_path

            if self._csv_file is not None:
                try:
                    self._csv_file.flush()
                    self._csv_file.close()
                except Exception:
                    pass

            self._csv_file = None
            self._csv_writer = None
            self._csv_path = None

            if path:
                print(f"Stopped CSV log: {path}")

            return path

    def is_logging(self):
        with self._log_lock:
            return self._csv_file is not None

    def get_log_path(self):
        with self._log_lock:
            return self._csv_path

    def _write_csv_sample(self, field):
        with self._log_lock:
            if self._csv_writer is None:
                return

            try:
                mapped = self.sensor_to_coil_field(field)
                self._csv_writer.writerow([
                    field["timestamp_us"],
                    f'{field["t_s"]:.6f}',
                    f'{mapped["bx_mT"]:.6f}',
                    f'{mapped["by_mT"]:.6f}',
                    f'{mapped["bz_mT"]:.6f}',
                    f'{mapped["mag_mT"]:.6f}',
                    f'{mapped["sensor_x_mT"]:.6f}',
                    f'{mapped["sensor_y_mT"]:.6f}',
                    f'{mapped["sensor_z_mT"]:.6f}',
                ])
            except Exception as e:
                print(f"CSV write failed: {e}")

    # ============================================================
    # MOTOR DRIVER ENABLE API
    # ============================================================
    def drivers_on(self):
        """Manually enables the ESCON motor drivers through the Teensy enable pins."""
        enabled = self._send_driver_command("on", expected=True)
        print("Teensy acknowledged enable signal ON")
        return enabled

    def drivers_off(self):
        """Manually disables the ESCON motor drivers through the Teensy enable pins."""
        enabled = self._send_driver_command("off", expected=False)
        print("Teensy acknowledged enable signal OFF")
        return enabled

    def drivers_status(self):
        """Query the Teensy's commanded enable state. Driver power is unmonitored."""
        return self._send_driver_command("status", expected=None)

    def _send_driver_command(self, action, expected=None, timeout_s=0.75):
        if not self.is_connected():
            raise ConnectionError("Not connected to Teensy.")

        self._drain_driver_acks()
        self._send(f"drivers {action}")

        deadline = time.perf_counter() + timeout_s
        last_state = None

        while time.perf_counter() < deadline:
            try:
                kind, enabled, _line = self._ack_queue.get(timeout=0.05)
            except queue.Empty:
                continue

            if kind != "drivers":
                continue

            last_state = enabled
            if expected is None or enabled == expected:
                self._drivers_enabled = enabled
                return enabled

        if last_state is not None:
            self._drivers_enabled = last_state
            raise RuntimeError(
                f"Teensy reported enable signal {'ON' if last_state else 'OFF'}, "
                f"expected {'ON' if expected else 'OFF'}."
            )

        raise TimeoutError("No enable acknowledgement from Teensy.")

    def _drain_driver_acks(self):
        kept = []
        while True:
            try:
                item = self._ack_queue.get_nowait()
            except queue.Empty:
                break
            if item[0] != "drivers":
                kept.append(item)

        for item in kept:
            self._ack_queue.put(item)

    def get_firmware_diagnostics(self, reset=False, timeout_s=0.75):
        """Requests firmware timing counters such as TMAG lateness and DAC writes."""
        if not self.is_connected():
            raise ConnectionError("Not connected to Teensy.")

        while True:
            try:
                self._diag_queue.get_nowait()
            except queue.Empty:
                break

        self._send("diag reset" if reset else "diag")

        try:
            values, _line = self._diag_queue.get(timeout=timeout_s)
            return values
        except queue.Empty as exc:
            raise TimeoutError("No diagnostic response received from Teensy.") from exc

    def set_drivers_enabled(self, enabled):
        if enabled:
            self.drivers_on()
        else:
            self.drivers_off()

    def are_drivers_enabled(self):
        return self._drivers_enabled

    # ============================================================
    # HARDWARE CALIBRATION FUNCTIONS
    # ============================================================
    def set_calibration(self, xP=1.0, xM=1.0, yP=1.0, yM=1.0, z=1.0):
        """
        Sends hardware calibration factors to the Teensy.
        Example: If X+ is outputting 20% too much field, pass xP=0.8.
        """
        self._send(f"cal {xP:.3f} {xM:.3f} {yP:.3f} {yM:.3f} {z:.3f}")
        print(f"Calibration updated: X+({xP}) X-({xM}) Y+({yP}) Y-({yM}) Z({z})")

    def load_dynamic_calibration_profile(self, path):
        self._dynamic_calibration_profile = DynamicCalibrationProfile.from_csv(path)
        return self._dynamic_calibration_profile

    def clear_dynamic_calibration_profile(self):
        self._dynamic_calibration_profile = None

    def get_dynamic_calibration_profile(self):
        return self._dynamic_calibration_profile

    # ============================================================
    # MAGNETIC FIELD API
    # ============================================================
    def stop(self):
        """
        Sets the DAC field command back to neutral.
        This intentionally does NOT disable the motor drivers.
        Use drivers_off() for that separate safety control.
        """
        self._send("stop")

    def f1(self, x, y, z, amp):
        """Unidirectional/static field."""
        self._send(f"f1 {x:.3f} {y:.3f} {z:.3f} {amp:.3f}")

    def single_coil_amps(self, channel, amps):
        """
        Drives one physical coil with a direct current command for calibration.

        Valid channels: xp, xm, yp, ym, z. This bypasses mT calibration factors.
        The firmware limits direct individual-coil commands to +/-10 A.
        """
        channel = str(channel).lower()
        if channel not in {"xp", "xm", "yp", "ym", "z"}:
            raise ValueError(f"Unknown coil channel: {channel}")

        amps = float(amps)
        if abs(amps) > 10.0:
            raise ValueError("Individual-coil calibration command is limited to +/-10 A.")

        self._send(f"coil {channel} {amps:.4f}")

    def f2(self, x, y, z, amp, hz):
        """Sinusoidal rotating field."""
        profile = self._dynamic_calibration_profile
        if profile is None:
            self._send(f"f2 {x:.3f} {y:.3f} {z:.3f} {amp:.3f} {hz:.3f}")
            return

        correction = profile.interpolate(hz)
        direction = -1.0 if float(hz) < 0 else 1.0
        phase_rad = {
            axis: direction * math.radians(correction[f"{axis}_phase_advance_deg"])
            for axis in ("x", "y", "z")
        }
        self._send(
            f"f2c {x:.3f} {y:.3f} {z:.3f} {amp:.3f} {hz:.3f} "
            f"{correction['x_command_multiplier']:.6f} "
            f"{correction['y_command_multiplier']:.6f} "
            f"{correction['z_command_multiplier']:.6f} "
            f"{phase_rad['x']:.6f} {phase_rad['y']:.6f} {phase_rad['z']:.6f}"
        )

    def f3(self, x, y, z, amp, hz):
        """Square rotating field."""
        self._send(f"f3 {x:.3f} {y:.3f} {z:.3f} {amp:.3f} {hz:.3f}")
