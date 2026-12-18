import math
import time

try:
    from pydualsense import pydualsense
except Exception:
    pydualsense = None


# ============================================================
# USER-CUSTOMIZABLE CONTROL SETTINGS
# ============================================================

# ------------------------------
# Keyboard direction map
# ------------------------------
# Your Arduino f2(x, y, z, amp, hz) command treats (x, y, z)
# as the ROTATION AXIS.
#
# A rotating field plane is perpendicular to its rotation axis:
#   YZ rotating field -> X rotation axis
#   XZ rotating field -> Y rotation axis
#   XY rotating field -> Z rotation axis
#
# Rolling convention on a horizontal surface:
#   W forward  -> +Y travel -> -X rotation axis
#   S backward -> -Y travel -> +X rotation axis
#   A left     -> -X travel -> -Y rotation axis
#   D right    -> +X travel -> +Y rotation axis
#   Z CCW      -> XY plane -> -Z axis
#   X CW       -> XY plane -> +Z axis
#
# If W/S are physically reversed, swap the signs for W and S.
# If A/D are physically reversed, swap the signs for A and D.
# If Z/X spin direction is reversed, swap the signs for Z and X.
KEYBOARD_DIRECTION_MAP = {
    "w": {
        "axis": (-1, 0, 0),
        "label": "Drive Forward | YZ rotating field | -X axis",
    },
    "s": {
        "axis": (1, 0, 0),
        "label": "Drive Backward | YZ rotating field | +X axis",
    },
    "a": {
        "axis": (0, -1, 0),
        "label": "Drive Left | XZ rotating field | -Y axis",
    },
    "d": {
        "axis": (0, 1, 0),
        "label": "Drive Right | XZ rotating field | +Y axis",
    },
    "z": {
        "axis": (0, 0, -1),
        "label": "Rotate CCW | XY rotating field | -Z axis",
    },
    "x": {
        "axis": (0, 0, 1),
        "label": "Rotate CW | XY rotating field | +Z axis",
    },
}


# ------------------------------
# DualSense behavior settings
# ------------------------------
DUALSENSE_SETTINGS = {
    "stick_deadzone": 0.12,
    "left_stick_deadzone": 0.10,
    "trigger_deadzone": 0.05,

    "default_amp_mt": 5.0,
    "min_amp_mt": 0.0,
    "max_amp_mt": 20.0,

    "default_max_freq_hz": 20.0,
    "min_max_freq_hz": 0.5,
    "max_max_freq_hz": 500.0,

    # R1/L1 max-frequency control. A click is precise; holding ramps quickly.
    "max_freq_click_step_hz": 0.5,
    "max_freq_hold_rate_hz_per_s": 2.0,
    "max_freq_hold_rate_max_hz_per_s": 40.0,

    # D-pad up/down field magnitude control. Holding uses the same ramp shape.
    "amp_click_step_mt": 0.1,
    "amp_hold_rate_mt_per_s": 0.4,
    "amp_hold_rate_max_mt_per_s": 5.0,

    "hold_delay_s": 1.0,
    "hold_rate_doubling_s": 1.0,

    # ============================================================
    # FREQUENCY / DRIVING FEEL SETTINGS
    # ============================================================
    # R2/L2 driving model:
    #   R2 = gas forward
    #   L2 = brake / reverse
    #
    # The model works like a videogame car:
    #   trigger input creates acceleration, not an immediate target frequency
    #   an opposite pedal brakes through zero before continuing in reverse
    #   no trigger coasts down toward 0, then snaps to 0

    # Full trigger acceleration as a fraction of max_freq per second.
    # 0.20 means full pedal changes frequency by 20% of max per second.
    "trigger_accel_fraction_per_s": 0.20,

    # Exponent > 1 gives finer low-pedal control and more response near full press.
    "trigger_response_exponent": 1.35,

    # Exponential coast-down rate when neither pedal is pressed.
    "frequency_coast_decay_per_s": 0.90,

    # L2 brakes forward motion harder before it becomes reverse throttle.
    "opposite_trigger_brake_multiplier": 2.5,

    # Once abs(freq) falls below this fraction of max_freq, snap straight to 0.
    # 0.20 means if max_freq = 20 Hz, coasting below 4 Hz becomes exactly 0.
    "frequency_snap_to_zero_fraction": 0.20,

    # Optional absolute minimum snap threshold in Hz.
    # This prevents tiny decimals from lingering when max_freq is small.
    "frequency_snap_to_zero_min_hz": 0.05,

    # L2 reverse strength relative to R2 forward throttle.
    # 1.0 means reverse has same power as forward.
    "reverse_throttle_multiplier": 1.0,

    # Rumble linearly increases from this fraction of either active limit:
    # calibrated vector field maximum, or selected max rotational frequency.
    "rumble_warning_start_fraction": 0.80,
}


# ------------------------------
# DualSense axis settings
# ------------------------------
# pydualsense on your setup appears to report stick values near:
#   center ≈ 0
#   full direction ≈ -128 to +127
#
# So the default stick_value_format is "signed_128".
#
# Other possible values:
#   "unsigned_255"  -> 0 to 255, center at 128
#   "normalized"    -> -1.0 to +1.0
DUALSENSE_AXIS_SETTINGS = {
    "stick_value_format": "signed_128",

    # Tune these if stick directions are reversed.
    "left_stick_x_sign": 1,      # left stick right = +X
    "left_stick_y_sign": -1,     # left stick up = +Y, because up is usually negative
    "right_stick_y_sign": -1,    # right stick up = positive elevation

    "max_elevation_deg": 90.0,
    # Right stick is an elevation-rate pedal. Full travel reaches +/-90 deg
    # in about 0.75 seconds from level; smaller travel moves more gently.
    "elevation_rate_deg_per_s": 120.0,
    "elevation_rate_exponent": 1.60,
}


# ------------------------------
# Default calibration values
# ------------------------------
DEFAULT_CALIBRATION = {
    "xP": "0.469184",
    "xM": "0.461846",
    "yP": "0.477028",
    "yM": "0.415142",
    "z": "1.193148",
}

MAX_DIRECT_COIL_AMPS = 10.0


# ============================================================
# VECTOR / VISUALIZATION MATH
# ============================================================
class VectorMath:
    @staticmethod
    def normalize(v):
        norm = math.sqrt(v[0] ** 2 + v[1] ** 2 + v[2] ** 2)

        if norm == 0:
            return (0, 0, 0)

        return (v[0] / norm, v[1] / norm, v[2] / norm)

    @staticmethod
    def cross_product(a, b):
        return (
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        )

    @staticmethod
    def rotation_basis(axis):
        """Mirror the Teensy basis used for rotating field commands."""
        normal = VectorMath.normalize(axis)
        if normal == (0, 0, 0):
            return (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)

        helper = (1.0, 0.0, 0.0) if abs(normal[0]) < 0.9 else (0.0, 0.0, 1.0)
        u = VectorMath.normalize(VectorMath.cross_product(normal, helper))
        v = VectorMath.cross_product(normal, u)
        return u, v

    @staticmethod
    def dot_product(a, b):
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]

    @staticmethod
    def rotate_vector(v, axis, theta):
        axis = VectorMath.normalize(axis)

        term1 = (
            v[0] * math.cos(theta),
            v[1] * math.cos(theta),
            v[2] * math.cos(theta),
        )

        cross = VectorMath.cross_product(axis, v)

        term2 = (
            cross[0] * math.sin(theta),
            cross[1] * math.sin(theta),
            cross[2] * math.sin(theta),
        )

        dot = VectorMath.dot_product(axis, v)
        scalar = dot * (1 - math.cos(theta))

        term3 = (
            axis[0] * scalar,
            axis[1] * scalar,
            axis[2] * scalar,
        )

        return (
            term1[0] + term2[0] + term3[0],
            term1[1] + term2[1] + term3[1],
            term1[2] + term2[2] + term3[2],
        )

    @staticmethod
    def clamp(value, min_value, max_value):
        return max(min_value, min(value, max_value))

    @staticmethod
    def rolling_motion_direction(axis, signed_rotation_hz=1.0):
        """Infer planar rolling direction for a horizontal (+Z normal) surface."""
        if abs(signed_rotation_hz) < 1e-9:
            return None
        axis = VectorMath.normalize(axis)
        direction_sign = -1.0 if signed_rotation_hz < 0.0 else 1.0
        motion = (
            axis[1] * direction_sign,
            -axis[0] * direction_sign,
            0.0,
        )
        normalized = VectorMath.normalize(motion)
        return None if normalized == (0, 0, 0) else normalized


class VisualizationManager:
    def __init__(self, canvas, canvas_width, canvas_height):
        self.canvas = canvas
        self.canvas_width = canvas_width
        self.canvas_height = canvas_height

        self.angle_animation = 0.0
        self.visual_axis = (0, 0, 1)
        self.visual_is_rotating = False
        self.visual_mode_label = "Unidirectional"
        self.visual_motion_direction = None

        # Green arrow = live measured TMAG field direction, in coil/system axes.
        self.measured_field = (0.0, 0.0, 0.0)
        self.show_measured_field = True
        self.measured_field_full_scale_mT = 25.0

        self.scale = min(canvas_width, canvas_height) * 0.45
        self.visual_y_sign = -1
        self.show_sphere = True

        self.axis_length = 1.05
        self.axis_color = "#BBBBBB"
        self.axis_label_color = "#777777"

    def resize(self, width, height):
        self.canvas_width = width
        self.canvas_height = height
        self.scale = min(width, height) * 0.45

    def update_state(self, axis, is_rotating, mode_label, motion_direction=None):
        axis = VectorMath.normalize(axis)
        if axis == (0, 0, 0):
            axis = (0, 0, 1)
        self.visual_axis = axis
        self.visual_is_rotating = is_rotating
        self.visual_mode_label = mode_label
        self.visual_motion_direction = (
            VectorMath.normalize(motion_direction)
            if motion_direction is not None
            else None
        )

    def update_measured_field(self, bx_mT, by_mT, bz_mT):
        try:
            bx = float(bx_mT)
            by = float(by_mT)
            bz = float(bz_mT)
        except Exception:
            bx, by, bz = 0.0, 0.0, 0.0

        mag = math.sqrt(bx * bx + by * by + bz * bz)
        if mag < 1e-6:
            self.measured_field = (0.0, 0.0, 0.0)
            return

        # Arrow length scales with measured magnitude, clipped at +/-25 mT full-scale.
        scale = min(1.0, mag / max(1e-6, self.measured_field_full_scale_mT))
        self.measured_field = ((bx / mag) * scale, (by / mag) * scale, (bz / mag) * scale)

    def project(self, x, y, z):
        y = self.visual_y_sign * y
        cx = self.canvas_width / 2
        cy = self.canvas_height / 2
        iso_x = (x - y) * math.cos(0.52)
        iso_y = (x + y) * math.sin(0.52) - z
        return cx + iso_x * self.scale, cy + iso_y * self.scale

    def draw_arrow_3d(self, vector, color, width=5, dashed=False):
        start_pt = self.project(0, 0, 0)
        end_pt = self.project(*vector)
        dash_style = (4, 4) if dashed else None
        self.canvas.create_line(start_pt[0], start_pt[1], end_pt[0], end_pt[1], fill=color, width=width, arrow="last", dash=dash_style)

    def draw_sphere_reference(self):
        cx = self.canvas_width / 2
        cy = self.canvas_height / 2
        r = self.scale
        self.canvas.create_oval(cx-r, cy-r, cx+r, cy+r, outline="#D5D5D5", width=2)
        self.canvas.create_oval(cx-r, cy-r*0.33, cx+r, cy+r*0.33, outline="#E0E0E0", width=1)
        self.canvas.create_oval(cx-r*0.33, cy-r, cx+r*0.33, cy+r, outline="#E0E0E0", width=1)
        # light diagonal great-circle hints
        self.canvas.create_line(cx-r*0.78, cy+r*0.45, cx+r*0.78, cy-r*0.45, fill="#EFEFEF", width=1)
        self.canvas.create_line(cx-r*0.78, cy-r*0.45, cx+r*0.78, cy+r*0.45, fill="#EFEFEF", width=1)

    def draw_axis_reference(self):
        origin = self.project(0, 0, 0)
        for vec, label in [((self.axis_length, 0, 0), "X"), ((0, self.axis_length, 0), "Y"), ((0, 0, self.axis_length), "Z")]:
            end = self.project(*vec)
            self.canvas.create_line(origin[0], origin[1], end[0], end[1], fill=self.axis_color, width=1, arrow="last")
            self.canvas.create_text(end[0], end[1], text=label, fill=self.axis_label_color, font=("Segoe UI", -10, "bold"))

    def draw_once(self):
        self.canvas.delete("all")
        if self.show_sphere:
            self.draw_sphere_reference()
        self.draw_axis_reference()

        axis = VectorMath.normalize(self.visual_axis)
        if axis == (0, 0, 0):
            axis = (0, 0, 1)

        # Blue arrow = requested/input axis or static direction.
        self.draw_arrow_3d(axis, color="blue", width=5)

        # Orange dashed arrow = commanded/expected rolling travel direction.
        if self.visual_motion_direction is not None:
            self.draw_arrow_3d(self.visual_motion_direction, color="#D97706", width=5, dashed=True)
            label_x, label_y = self.project(*self.visual_motion_direction)
            self.canvas.create_text(
                label_x + 8,
                label_y - 10,
                text="Travel",
                fill="#B45309",
                font=("Segoe UI", -10, "bold"),
                anchor="w",
            )

        # Red arrow = currently animated rotating field vector around the selected axis.
        if self.visual_is_rotating:
            ax, ay, az = axis
            if abs(ax) < 0.1 and abs(ay) < 0.1:
                perp = (1, 0, 0)
            else:
                perp = VectorMath.normalize((-ay, ax, 0))
            self.angle_animation += 0.12
            rot_vec = VectorMath.rotate_vector(perp, axis, self.angle_animation)
            self.draw_arrow_3d(rot_vec, color="red", width=5)

        # Green arrow = measured field, length proportional to magnitude.
        if self.show_measured_field and self.measured_field != (0.0, 0.0, 0.0):
            self.draw_arrow_3d(self.measured_field, color="green", width=4)

# ============================================================
# HARDWARE / BASIC COMMAND LOGIC
# ============================================================
class HardwareManager:
    def __init__(self, mag):
        self.mag = mag

    def get_ports(self):
        ports = self.mag.get_ports()

        if len(ports) == 0:
            return ["No Ports"]

        return ports

    def toggle_connection(self, selected_port):
        if self.mag.is_connected():
            self.mag.disconnect()

            return {
                "connected": False,
                "button_text": "Connect",
                "button_color": "gray",
                "status_text": "Disconnected",
                "status_color": "red",
                "push_calibration": False,
            }

        if selected_port == "No Ports":
            return {
                "connected": False,
                "button_text": "Connect",
                "button_color": "gray",
                "status_text": "No valid port selected",
                "status_color": "red",
                "push_calibration": False,
            }

        if self.mag.connect(selected_port):
            return {
                "connected": True,
                "button_text": "Disconnect",
                "button_color": "red",
                "status_text": f"Connected: {selected_port}",
                "status_color": "green",
                "push_calibration": True,
            }

        return {
            "connected": False,
            "button_text": "Connect",
            "button_color": "gray",
            "status_text": "Error connecting",
            "status_color": "red",
            "push_calibration": False,
        }

    def push_calibration(self, xp, xm, yp, ym, z):
        try:
            self.mag.set_calibration(
                float(xp),
                float(xm),
                float(yp),
                float(ym),
                float(z),
            )

            return True, "Successfully pushed calibration to hardware."

        except ValueError:
            return False, "Error: Calibration values must be valid numbers."

        except Exception as e:
            return False, f"Calibration push failed: {e}"

    def drivers_on(self):
        try:
            enabled = self.mag.drivers_on()
            if enabled:
                return True, "Enable signal: ON"
            return False, "Teensy did not acknowledge enable ON."
        except Exception as e:
            return False, f"Enable ON failed: {e}"

    def drivers_off(self):
        try:
            enabled = self.mag.drivers_off()
            if not enabled:
                return True, "Enable signal: OFF"
            return False, "Teensy did not acknowledge enable OFF."
        except Exception as e:
            return False, f"Enable OFF failed: {e}"

    def drivers_are_on(self):
        try:
            return self.mag.are_drivers_enabled()
        except Exception:
            return False

    def get_firmware_diagnostics(self, reset=False):
        try:
            return True, self.mag.get_firmware_diagnostics(reset=reset)
        except Exception as e:
            return False, f"Firmware diagnostics failed: {e}"

    def safe_stop_disconnect(self):
        try:
            self.mag.stop()
        except Exception:
            pass

        try:
            if self.mag.is_connected():
                self.mag.disconnect()
        except Exception:
            pass


class BasicCommandManager:
    def __init__(self, mag):
        self.mag = mag

    def spherical_to_cartesian(self, r, theta_deg, phi_deg):
        theta = math.radians(theta_deg)
        phi = math.radians(phi_deg)

        x = math.sin(theta) * math.cos(phi)
        y = math.sin(theta) * math.sin(phi)
        z = math.cos(theta)

        return x, y, z

    def get_cartesian_vector(self, coord_mode, v1, v2, v3):
        try:
            v1 = float(v1)
            v2 = float(v2)
            v3 = float(v3)

            if coord_mode == "Cartesian":
                return (v1, v2, v3)

            return self.spherical_to_cartesian(v1, v2, v3)

        except Exception:
            return (0, 0, 1)

    def get_calibrated_axis_limits(self, calibration=None):
        """Return maximum unclipped commanded field for each physical axis."""
        if hasattr(self.mag, 'get_helm_axis_limits'):
            limits = self.mag.get_helm_axis_limits()
            if limits is not None:
                return limits
        calibration = calibration or DEFAULT_CALIBRATION

        def positive_factor(key):
            value = float(calibration[key])
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"Calibration factor {key} must be positive.")
            return value

        x_factor = max(positive_factor("xP"), positive_factor("xM"))
        y_factor = max(positive_factor("yP"), positive_factor("yM"))
        z_factor = positive_factor("z")

        return {
            "x": MAX_DIRECT_COIL_AMPS / x_factor,
            "y": MAX_DIRECT_COIL_AMPS / y_factor,
            "z": MAX_DIRECT_COIL_AMPS / z_factor,
        }

    def get_max_calibrated_amplitude(
        self, coord_mode, v1, v2, v3, mode, calibration=None, hz_text=None
    ):
        """Return the largest amplitude command that does not clip any coil."""
        try:
            raw_vector = (
                (float(v1), float(v2), float(v3))
                if coord_mode == "Cartesian"
                else self.spherical_to_cartesian(float(v1), float(v2), float(v3))
            )
        except (TypeError, ValueError):
            raise ValueError("Field direction values must be numeric.")

        if not all(math.isfinite(component) for component in raw_vector):
            raise ValueError("Field direction values must be finite.")

        axis = VectorMath.normalize(raw_vector)
        if hasattr(self.mag, 'get_helm_field_limit'):
            if mode == "Unidirectional" and not any(axis):
                return None
            limit = self.mag.get_helm_field_limit(axis, rotating=mode != "Unidirectional", square=mode == "Square")
            if limit is not None:
                return limit
        axis_limits = self.get_calibrated_axis_limits(calibration)
        dynamic_profile = self.mag.get_dynamic_calibration_profile() if self.mag else None
        if mode == "Sinusoid" and dynamic_profile is not None:
            try:
                correction = dynamic_profile.interpolate(float(hz_text))
            except (TypeError, ValueError):
                raise ValueError("Frequency must be numeric for dynamic calibration.")
            axis_limits = {
                "x": correction["x_max_output_mT"],
                "y": correction["y_max_output_mT"],
                "z": correction["z_max_output_mT"],
            }

        if mode == "Unidirectional":
            demand = tuple(abs(component) for component in axis)
            if max(demand) == 0:
                return None
        else:
            u, v = VectorMath.rotation_basis(axis)
            if mode == "Square":
                demand = tuple(abs(u[i]) + abs(v[i]) for i in range(3))
            else:
                demand = tuple(math.sqrt(u[i] ** 2 + v[i] ** 2) for i in range(3))

        limits = (axis_limits["x"], axis_limits["y"], axis_limits["z"])
        active_limits = [limits[i] / demand[i] for i in range(3) if demand[i] > 1e-9]
        return min(active_limits) if active_limits else None

    def send_command(self, coord_mode, v1, v2, v3, amp_text, hz_text, mode):
        x, y, z = self.get_cartesian_vector(coord_mode, v1, v2, v3)

        try:
            amp = float(amp_text)
        except ValueError:
            amp = 1.0

        if mode == "Unidirectional":
            self.mag.f1(x, y, z, amp)

            return {
                "axis": (x, y, z),
                "is_rotating": False,
                "mode_label": "Unidirectional",
            }

        try:
            hz = float(hz_text)
        except ValueError:
            hz = 1.0

        if mode == "Sinusoid":
            self.mag.f2(x, y, z, amp, hz)

        elif mode == "Square":
            self.mag.f3(x, y, z, amp, hz)

        return {
            "axis": (x, y, z),
            "is_rotating": True,
            "mode_label": mode,
        }

    def stop(self):
        self.mag.stop()

        return {
            "axis": None,
            "is_rotating": False,
            "mode_label": "Stopped",
        }


# ============================================================
# KEYBOARD CONTROL LOGIC
# ============================================================
class KeyboardControlManager:
    def __init__(self, mag, direction_map=None):
        self.mag = mag
        self.direction_map = direction_map if direction_map is not None else KEYBOARD_DIRECTION_MAP
        self.active_key = None

    def valid_keys(self):
        return list(self.direction_map.keys())

    def start_or_toggle_command(self, key, amp_text, hz_text):
        if key not in self.direction_map:
            return {
                "action": "ignore",
                "active_key": self.active_key,
            }

        if self.active_key == key:
            return self.stop()

        self.active_key = key

        return self.send_command(key, amp_text, hz_text)

    def send_command(self, key, amp_text, hz_text):
        try:
            hz = float(hz_text)
            amp = float(amp_text)
            if not math.isfinite(hz) or not math.isfinite(amp) or amp < 0:
                raise ValueError('Values must be finite; field strength cannot be negative.')
        except (ValueError, TypeError):
            self.mag.stop()
            self.active_key = None
            return {
                "action": "error", "active_key": None,
                "status_text": "Command stopped: enter valid numeric Hz and mT values.",
                "status_color": "#c43e4a",
            }

        cmd = self.direction_map[key]
        x, y, z = cmd["axis"]
        motion_direction = VectorMath.rolling_motion_direction((x, y, z), hz)

        self.mag.f2(x, y, z, amp, hz)

        return {
            "action": "command",
            "active_key": key,
            "axis": (x, y, z),
            "motion_direction": motion_direction,
            "is_rotating": True,
            "mode_label": "Keyboard Rotation",
            "status_text": f"Current Command: {cmd['label']} | {hz:.2f} Hz | {amp:.2f} mT",
            "status_color": "green",
        }

    def stop(self):
        self.mag.stop()
        self.active_key = None

        return {
            "action": "stop",
            "active_key": None,
            "axis": None,
            "motion_direction": None,
            "is_rotating": False,
            "mode_label": "Stopped",
            "status_text": "Current Command: Stopped",
            "status_color": "gray",
        }


# ============================================================
# DUALSENSE CONTROL LOGIC
# ============================================================
class DualSenseManager:
    def __init__(self, mag, calibration_provider=None):
        self.mag = mag
        self.limit_calculator = BasicCommandManager(mag)
        self.calibration_provider = calibration_provider

        self.ds = None
        self.connected = False
        self.output_on = False
        self.mode = "unidirectional"  # "unidirectional", "sinusoid", "square"

        self.amp = DUALSENSE_SETTINGS["default_amp_mt"]
        self.freq = 0.0
        self.max_freq = DUALSENSE_SETTINGS["default_max_freq_hz"]
        self.rotation_sign = 1

        self.vector = (1.0, 0.0, 0.0)
        self.theta_deg = 0.0
        self.last_left_xy = (1.0, 0.0)

        self.last_time = None
        self.last_command = None
        self.prev_buttons = {}
        self.button_press_times = {}
        self.rumble_last_value = None
        self.last_error = ""

    def connect(self):
        if pydualsense is None:
            self.connected = False
            self.last_error = "pydualsense is not installed or could not be imported."
            return False

        try:
            if self.ds is not None:
                try:
                    self.ds.close()
                except Exception:
                    pass

            self.ds = pydualsense()
            self.ds.init()

            self.connected = True
            self.last_time = time.time()
            self.last_command = None
            self.last_error = ""

            return True

        except Exception as e:
            self.ds = None
            self.connected = False
            self.last_error = str(e)

            return False

    def disconnect(self):
        self.stop()

        try:
            if self.ds is not None:
                self.ds.close()
        except Exception:
            pass

        self.ds = None
        self.connected = False

    def update(self, active=True):
        if not self.connected or self.ds is None:
            return

        try:
            now = time.time()

            if self.last_time is None:
                dt = 0.05
            else:
                dt = now - self.last_time

            dt = VectorMath.clamp(dt, 0.001, 0.20)
            self.last_time = now

            if active:
                self.process_input(dt)

        except Exception as e:
            self.connected = False
            self.last_error = str(e)
            self.ds = None

    def stop(self):
        try:
            self.mag.stop()
        except Exception:
            pass

        self.output_on = False
        self.freq = 0.0
        self.last_command = None
        self.set_rumble(0)

    def reset(self):
        self.output_on = False
        self.mode = "unidirectional"
        self.amp = DUALSENSE_SETTINGS["default_amp_mt"]
        self.freq = 0.0
        self.max_freq = DUALSENSE_SETTINGS["default_max_freq_hz"]
        self.rotation_sign = 1
        self.vector = (1.0, 0.0, 0.0)
        self.theta_deg = 0.0
        self.last_left_xy = (1.0, 0.0)
        self.last_command = None
        self.prev_buttons = {}
        self.button_press_times = {}

        self.stop()

    def get_display_state(self):
        x, y, z = self.vector
        motion_direction = self.get_motion_direction()

        return {
            "connected": self.connected,
            "output_on": self.output_on,
            "mode": self.mode,
            "amp": self.amp,
            "freq": self.freq,
            "max_freq": self.max_freq,
            "rotation_sign": self.rotation_sign,
            "x": x,
            "y": y,
            "z": z,
            "motion_direction": motion_direction,
            "theta_deg": self.theta_deg,
            "last_error": self.last_error,
        }

    def get_motion_direction(self):
        if self.mode == "unidirectional":
            return None

        direction = self.last_left_xy
        if self.rotation_sign * self.freq < 0.0:
            direction = (-direction[0], -direction[1])
        return (direction[0], direction[1], 0.0)

    def process_input(self, dt):
        state = self.ds.state

        lx = self.normalize_stick_value(
            self.safe_state_value(state, ["LX", "leftX", "left_x"], 0.0)
        )
        ly = self.normalize_stick_value(
            self.safe_state_value(state, ["LY", "leftY", "left_y"], 0.0)
        )
        ry = self.normalize_stick_value(
            self.safe_state_value(state, ["RY", "rightY", "right_y"], 0.0)
        )

        l2_raw = self.safe_state_value(
            state,
            ["L2_value", "l2_value", "L2Value", "left_trigger"],
            0,
        )
        r2_raw = self.safe_state_value(
            state,
            ["R2_value", "r2_value", "R2Value", "right_trigger"],
            0,
        )

        l2 = self.normalize_trigger_value(l2_raw)
        r2 = self.normalize_trigger_value(r2_raw)

        stick_deadzone = DUALSENSE_SETTINGS["stick_deadzone"]

        if abs(ry) < stick_deadzone:
            ry = 0.0

        cross = self.safe_state_bool(state, ["cross", "Cross", "btn_cross", "x"])
        circle = self.safe_state_bool(state, ["circle", "Circle", "btn_circle"])
        square = self.safe_state_bool(state, ["square", "Square", "btn_square"])
        triangle = self.safe_state_bool(state, ["triangle", "Triangle", "btn_triangle"])

        l1 = self.safe_state_bool(state, ["L1", "l1", "btn_l1"])
        r1 = self.safe_state_bool(state, ["R1", "r1", "btn_r1"])
        r3 = self.safe_state_bool(
            state,
            ["R3", "r3", "btn_r3", "right_stick_button", "rightStickButton"],
        )

        dpad_up = self.safe_state_bool(state, ["DpadUp", "dpad_up", "up", "Up"])
        dpad_down = self.safe_state_bool(state, ["DpadDown", "dpad_down", "down", "Down"])
        dpad_left = self.safe_state_bool(state, ["DpadLeft", "dpad_left", "left", "Left"])
        dpad_right = self.safe_state_bool(state, ["DpadRight", "dpad_right", "right", "Right"])

        dpad = self.safe_state_value(state, ["dpad", "Dpad", "DPad", "hat"], None)

        if dpad is not None:
            dpad_up = dpad_up or self.dpad_matches(dpad, "up")
            dpad_down = dpad_down or self.dpad_matches(dpad, "down")
            dpad_left = dpad_left or self.dpad_matches(dpad, "left")
            dpad_right = dpad_right or self.dpad_matches(dpad, "right")

        # X toggles output.
        if self.button_pressed_now("cross", cross):
            self.output_on = not self.output_on

            if not self.output_on:
                self.stop()

        # Mode selection.
        if self.button_pressed_now("circle", circle):
            self.mode = "sinusoid"
            self.last_command = None

        if self.button_pressed_now("square", square):
            self.mode = "square"
            self.last_command = None

        if self.button_pressed_now("triangle", triangle):
            self.mode = "unidirectional"
            self.last_command = None

        # Rotation orientation.
        if self.button_pressed_now("dpad_right", dpad_right):
            self.rotation_sign = 1
            self.last_command = None

        if self.button_pressed_now("dpad_left", dpad_left):
            self.rotation_sign = -1
            self.last_command = None

        self.update_max_frequency(l1, r1, dt)
        self.update_amplitude(dpad_up, dpad_down, dt)
        self.update_frequency_from_triggers(l2, r2, dt)

        if self.button_pressed_now("r3", r3):
            self.theta_deg = 0.0
            self.last_command = None
        else:
            self.update_elevation_from_stick(ry, dt)

        x, y, z = self.calculate_vector(lx, ly)

        self.vector = (x, y, z)

        self.update_rumble()

        if self.output_on:
            self.send_live_command()

    def update_max_frequency(self, l1, r1, dt):
        if self.button_pressed_now("r1", r1):
            self.max_freq += DUALSENSE_SETTINGS["max_freq_click_step_hz"]

        if self.button_pressed_now("l1", l1):
            self.max_freq -= DUALSENSE_SETTINGS["max_freq_click_step_hz"]

        r1_rate = self.accelerated_hold_rate(
            self.button_held_time("r1", r1),
            DUALSENSE_SETTINGS["max_freq_hold_rate_hz_per_s"],
            DUALSENSE_SETTINGS["max_freq_hold_rate_max_hz_per_s"],
        )
        l1_rate = self.accelerated_hold_rate(
            self.button_held_time("l1", l1),
            DUALSENSE_SETTINGS["max_freq_hold_rate_hz_per_s"],
            DUALSENSE_SETTINGS["max_freq_hold_rate_max_hz_per_s"],
        )
        self.max_freq += (r1_rate - l1_rate) * dt

        self.max_freq = VectorMath.clamp(
            self.max_freq,
            DUALSENSE_SETTINGS["min_max_freq_hz"],
            DUALSENSE_SETTINGS["max_max_freq_hz"],
        )

        self.freq = VectorMath.clamp(
            self.freq,
            -self.max_freq,
            self.max_freq,
        )

    def update_amplitude(self, dpad_up, dpad_down, dt):
        if self.button_pressed_now("dpad_up", dpad_up):
            self.amp += DUALSENSE_SETTINGS["amp_click_step_mt"]

        if self.button_pressed_now("dpad_down", dpad_down):
            self.amp -= DUALSENSE_SETTINGS["amp_click_step_mt"]

        up_rate = self.accelerated_hold_rate(
            self.button_held_time("dpad_up", dpad_up),
            DUALSENSE_SETTINGS["amp_hold_rate_mt_per_s"],
            DUALSENSE_SETTINGS["amp_hold_rate_max_mt_per_s"],
        )
        down_rate = self.accelerated_hold_rate(
            self.button_held_time("dpad_down", dpad_down),
            DUALSENSE_SETTINGS["amp_hold_rate_mt_per_s"],
            DUALSENSE_SETTINGS["amp_hold_rate_max_mt_per_s"],
        )
        self.amp += (up_rate - down_rate) * dt

        self.amp = VectorMath.clamp(
            self.amp,
            DUALSENSE_SETTINGS["min_amp_mt"],
            DUALSENSE_SETTINGS["max_amp_mt"],
        )

    @staticmethod
    def accelerated_hold_rate(held_time, initial_rate, maximum_rate):
        hold_delay = DUALSENSE_SETTINGS["hold_delay_s"]
        if held_time <= hold_delay:
            return 0.0

        ramp_time = held_time - hold_delay
        doubling_time = DUALSENSE_SETTINGS["hold_rate_doubling_s"]
        multiplier = 2.0 ** (ramp_time / doubling_time)
        return min(initial_rate * multiplier, maximum_rate)

    def update_frequency_from_triggers(self, l2, r2, dt):
        """
        Videogame-car-style frequency model.

        R2 = forward gas.
        L2 = brake / reverse.

        Core idea:
          freq behaves like velocity.
          triggers apply signed acceleration.
          an opposite pedal applies stronger braking until velocity crosses 0.

        This means:
          - Full R2 accelerates toward +max_freq.
          - Partial R2 accelerates more gently, but can still reach +max_freq.
          - Full L2 brakes forward motion, then reverses toward -max_freq.
          - Partial L2 brakes or reverses more gently.
          - No trigger input coasts down toward 0, then snaps to 0 below threshold.
        """
        r2_amount = self.shaped_trigger_amount(r2)
        l2_amount = self.shaped_trigger_amount(l2)
        pedal = r2_amount - (
            l2_amount * DUALSENSE_SETTINGS["reverse_throttle_multiplier"]
        )

        base_accel = DUALSENSE_SETTINGS["trigger_accel_fraction_per_s"] * self.max_freq
        brake_multiplier = DUALSENSE_SETTINGS["opposite_trigger_brake_multiplier"]

        if abs(pedal) > 0.0:
            drive_direction = 1.0 if pedal > 0.0 else -1.0
            acceleration = base_accel * abs(pedal)

            if self.freq * drive_direction < 0.0:
                acceleration *= brake_multiplier

            self.freq += drive_direction * acceleration * dt
        else:
            coast_decay = DUALSENSE_SETTINGS["frequency_coast_decay_per_s"]
            self.freq *= math.exp(-coast_decay * dt)
            self.apply_frequency_coast_snap()

        self.freq = VectorMath.clamp(
            self.freq,
            -self.max_freq,
            self.max_freq,
        )

    @staticmethod
    def shaped_trigger_amount(value):
        deadzone = DUALSENSE_SETTINGS["trigger_deadzone"]
        if value <= deadzone:
            return 0.0

        normalized = (value - deadzone) / (1.0 - deadzone)
        exponent = DUALSENSE_SETTINGS["trigger_response_exponent"]
        return normalized ** exponent

    def apply_frequency_coast_snap(self):
        """
        Snap frequency straight to 0 once it is below the customizable threshold.

        Example:
          max_freq = 20 Hz
          frequency_snap_to_zero_fraction = 0.20

          snap threshold = 4 Hz

        Once abs(freq) < 4 Hz with no trigger input, freq becomes exactly 0.
        """
        snap_fraction = DUALSENSE_SETTINGS["frequency_snap_to_zero_fraction"]
        snap_min_hz = DUALSENSE_SETTINGS["frequency_snap_to_zero_min_hz"]

        snap_threshold = max(
            snap_fraction * self.max_freq,
            snap_min_hz,
        )

        if abs(self.freq) < snap_threshold:
            self.freq = 0.0

    def update_elevation_from_stick(self, ry, dt):
        signed_input = DUALSENSE_AXIS_SETTINGS["right_stick_y_sign"] * ry
        deadzone = DUALSENSE_SETTINGS["stick_deadzone"]

        if abs(signed_input) <= deadzone:
            return

        normalized = (abs(signed_input) - deadzone) / (1.0 - deadzone)
        exponent = DUALSENSE_AXIS_SETTINGS["elevation_rate_exponent"]
        rate_fraction = normalized ** exponent
        direction = 1.0 if signed_input > 0.0 else -1.0

        self.theta_deg += (
            direction
            * DUALSENSE_AXIS_SETTINGS["elevation_rate_deg_per_s"]
            * rate_fraction
            * dt
        )
        self.theta_deg = VectorMath.clamp(
            self.theta_deg,
            -DUALSENSE_AXIS_SETTINGS["max_elevation_deg"],
            DUALSENSE_AXIS_SETTINGS["max_elevation_deg"],
        )

    def calculate_vector(self, lx, ly):
        xy_x = DUALSENSE_AXIS_SETTINGS["left_stick_x_sign"] * lx
        xy_y = DUALSENSE_AXIS_SETTINGS["left_stick_y_sign"] * ly

        xy_mag = math.sqrt(xy_x ** 2 + xy_y ** 2)

        if xy_mag > DUALSENSE_SETTINGS["left_stick_deadzone"]:
            xy_x /= xy_mag
            xy_y /= xy_mag
            self.last_left_xy = (xy_x, xy_y)
        else:
            xy_x, xy_y = self.last_left_xy

        if self.mode == "unidirectional":
            axis_x, axis_y = xy_x, xy_y
        else:
            # For rolling on a horizontal surface, a positive rotation about
            # (-travel_y, travel_x, 0) produces the requested XY travel heading.
            axis_x, axis_y = -xy_y, xy_x

        theta_rad = math.radians(self.theta_deg)

        x = math.cos(theta_rad) * axis_x
        y = math.cos(theta_rad) * axis_y
        z = math.sin(theta_rad)

        return x, y, z

    def send_live_command(self):
        x, y, z = self.vector

        command_state = (
            self.mode,
            round(x, 2),
            round(y, 2),
            round(z, 2),
            round(self.amp, 1),
            round(self.freq, 2),
            round(self.max_freq, 1),
            self.rotation_sign,
            self.output_on,
        )

        if command_state == self.last_command:
            return

        self.last_command = command_state

        if self.mode == "unidirectional":
            self.mag.f1(x, y, z, self.amp)

        elif self.mode == "sinusoid":
            command_freq = self.rotation_sign * self.freq
            self.mag.f2(x, y, z, self.amp, command_freq)

        elif self.mode == "square":
            command_freq = self.rotation_sign * self.freq
            self.mag.f3(x, y, z, self.amp, command_freq)

    def update_rumble(self):
        magnitude_intensity = self.warning_intensity(
            self.amp,
            self.get_current_max_amplitude(),
        )
        frequency_intensity = 0.0
        if self.mode in ("sinusoid", "square"):
            frequency_intensity = self.warning_intensity(
                abs(self.freq),
                self.max_freq,
            )

        self.set_rumble(int(255 * max(magnitude_intensity, frequency_intensity)))

    def get_current_max_amplitude(self):
        mode = {
            "unidirectional": "Unidirectional",
            "sinusoid": "Sinusoid",
            "square": "Square",
        }.get(self.mode)
        if mode is None:
            return None

        calibration = DEFAULT_CALIBRATION
        if self.calibration_provider is not None:
            try:
                calibration = self.calibration_provider()
            except Exception:
                calibration = DEFAULT_CALIBRATION

        try:
            return self.limit_calculator.get_max_calibrated_amplitude(
                "Cartesian",
                self.vector[0],
                self.vector[1],
                self.vector[2],
                mode,
                calibration,
                abs(self.freq),
            )
        except (KeyError, TypeError, ValueError):
            return None

    @staticmethod
    def warning_intensity(value, limit):
        if limit is None or not math.isfinite(limit) or limit <= 0.0:
            return 0.0

        start_fraction = DUALSENSE_SETTINGS["rumble_warning_start_fraction"]
        start = start_fraction * limit
        span = limit - start
        if span <= 0.0:
            return 0.0

        return VectorMath.clamp((abs(value) - start) / span, 0.0, 1.0)

    def set_rumble(self, value):
        if self.ds is None:
            return

        value = int(VectorMath.clamp(value, 0, 255))

        if value == self.rumble_last_value:
            return

        self.rumble_last_value = value

        try:
            if hasattr(self.ds, "setLeftMotor"):
                self.ds.setLeftMotor(value)

            if hasattr(self.ds, "setRightMotor"):
                self.ds.setRightMotor(value)

        except Exception:
            pass

    def normalize_stick_value(self, value):
        """
        Converts pydualsense stick values to -1.0 ... +1.0.

        Your current pydualsense output appears to be signed raw values:
          center ≈ 0
          full scale ≈ -128 to +127

        The format can be changed at the top of this file using:
          DUALSENSE_AXIS_SETTINGS["stick_value_format"]
        """
        try:
            value = float(value)
        except Exception:
            return 0.0

        stick_format = DUALSENSE_AXIS_SETTINGS.get(
            "stick_value_format",
            "signed_128",
        )

        if stick_format == "signed_128":
            return VectorMath.clamp(value / 128.0, -1.0, 1.0)

        if stick_format == "unsigned_255":
            if value >= 128.0:
                return VectorMath.clamp((value - 128.0) / 127.0, -1.0, 1.0)
            else:
                return VectorMath.clamp((value - 128.0) / 128.0, -1.0, 1.0)

        if stick_format == "normalized":
            return VectorMath.clamp(value, -1.0, 1.0)

        return VectorMath.clamp(value / 128.0, -1.0, 1.0)

    def normalize_trigger_value(self, value):
        try:
            value = float(value)
        except Exception:
            return 0.0

        if value <= 1.0:
            return VectorMath.clamp(value, 0.0, 1.0)

        return VectorMath.clamp(value / 255.0, 0.0, 1.0)

    def safe_state_value(self, state, names, default=None):
        for name in names:
            if hasattr(state, name):
                try:
                    return getattr(state, name)
                except Exception:
                    pass

        return default

    def safe_state_bool(self, state, names):
        value = self.safe_state_value(state, names, False)
        return bool(value)

    def dpad_matches(self, dpad_value, direction):
        try:
            if isinstance(dpad_value, str):
                return direction in dpad_value.lower()

            if isinstance(dpad_value, tuple) and len(dpad_value) >= 2:
                x, y = dpad_value[0], dpad_value[1]

                if direction == "up":
                    return y > 0

                if direction == "down":
                    return y < 0

                if direction == "right":
                    return x > 0

                if direction == "left":
                    return x < 0

            if isinstance(dpad_value, int):
                mapping = {
                    "up": [1],
                    "right": [2],
                    "down": [3],
                    "left": [4],
                }

                return dpad_value in mapping.get(direction, [])

        except Exception:
            return False

        return False

    def button_pressed_now(self, name, current_value):
        previous = self.prev_buttons.get(name, False)
        self.prev_buttons[name] = current_value

        if current_value and not previous:
            self.button_press_times[name] = time.time()
            return True

        return False

    def button_held_time(self, name, current_value):
        if not current_value:
            self.button_press_times.pop(name, None)
            return 0.0

        if name not in self.button_press_times:
            self.button_press_times[name] = time.time()

        return time.time() - self.button_press_times[name]

    def debug_state_names(self):
        if self.ds is None:
            print("No DualSense controller connected.")
            return

        print("pydualsense state attributes:")
        print(dir(self.ds.state))
