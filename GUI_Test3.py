
import customtkinter as ctk
from tkinter import filedialog
import math
import sys
import time
from pathlib import Path


from GUI_Helper_Teensy_Lib import MagneticControllerLib
from GUI_Helper_DualSense_Lib import (
    DEFAULT_CALIBRATION,
    HardwareManager,
    BasicCommandManager,
    KeyboardControlManager,
    DualSenseManager,
    VisualizationManager,
)


DEFAULT_DYNAMIC_PROFILE_RESOURCE = Path("assets") / "default_dynamic_calibration_profile.csv"


def bundled_resource_path(relative_path):
    base_path = Path(getattr(sys, "_MEIPASS", Path(__file__).resolve().parent))
    return base_path / relative_path


class FieldPlotCanvas(ctk.CTkCanvas):
    """Lightweight scrolling plot for live magnetic field data."""

    def __init__(self, parent, title, y_min=-25.0, y_max=25.0, window_s=5.0, line_color="#2E7D32", **kwargs):
        super().__init__(parent, bg="#ffffff", highlightthickness=1, highlightbackground="#dce5ed", **kwargs)
        self.title = title
        self.y_min = y_min
        self.y_max = y_max
        self.window_s = window_s
        self.line_color = line_color
        self.grid_color = "#e3eaf0"
        self.text_color = "#64748b"

    def set_data(self, history, key):
        self.delete("all")
        w = max(20, int(self.winfo_width()))
        h = max(20, int(self.winfo_height()))

        # title
        self.create_text(w / 2, 14, text=self.title, fill=self.text_color, font=("Segoe UI", -12, "bold"))

        left = 34
        right = w - 8
        top = 28
        bottom = h - 20
        plot_w = max(1, right - left)
        plot_h = max(1, bottom - top)

        # grid and y labels
        for frac, label in [(0, self.y_max), (0.5, 0), (1, self.y_min)]:
            y = top + frac * plot_h
            self.create_line(left, y, right, y, fill=self.grid_color)
            self.create_text(left - 5, y, text=f"{label:g}", fill=self.text_color, anchor="e", font=("Segoe UI", -9))

        # vertical grid lines
        for i in range(6):
            x = left + i * plot_w / 5
            self.create_line(x, top, x, bottom, fill="#edf2f7")

        self.create_rectangle(left, top, right, bottom, outline="#dce5ed")

        if not history:
            return

        t_latest = history[-1].get("t_s", 0.0)
        t_start = max(0.0, t_latest - self.window_s)
        pts = []
        for sample in history:
            t = sample.get("t_s", 0.0)
            if t < t_start:
                continue
            v = float(sample.get(key, 0.0))
            v = max(self.y_min, min(self.y_max, v))
            x = left + ((t - t_start) / self.window_s) * plot_w
            y = bottom - ((v - self.y_min) / (self.y_max - self.y_min)) * plot_h
            pts.extend([x, y])

        if len(pts) >= 4:
            self.create_line(*pts, fill=self.line_color, width=2)


class DynamicLimitPlotCanvas(ctk.CTkCanvas):
    """Plot compensated maximum field envelopes from an imported profile."""

    SERIES = {
        "Physical Axes": [
            ("X output", "x_max_output_mT", "#D84A3A", None),
            ("Y output", "y_max_output_mT", "#2E8B57", (12, 5)),
            ("Z output", "z_max_output_mT", "#4056D6", (3, 4)),
        ],
        "Rotating Planes": [
            ("About X (YZ)", "rotation_about_x_max_mT", "#D84A3A", None),
            ("About Y (XZ)", "rotation_about_y_max_mT", "#2E8B57", (12, 5)),
            ("About Z (XY)", "rotation_about_z_max_mT", "#4056D6", (3, 4)),
        ],
    }
    OVERLAP_TOLERANCE_MT = 0.03

    def __init__(self, parent, **kwargs):
        super().__init__(
            parent,
            bg="#FFFFFF",
            highlightthickness=1,
            highlightbackground="#C5C5C5",
            **kwargs,
        )
        self.profile = None
        self.mode = "Rotating Planes"
        self.bind("<Configure>", lambda _event: self.draw_plot())

    def set_profile(self, profile, mode=None):
        self.profile = profile
        if mode is not None:
            self.mode = mode
        self.draw_plot()

    @staticmethod
    def format_frequency_range(start_hz, end_hz):
        if start_hz == end_hz:
            return f"{start_hz:g} Hz"
        return f"{start_hz:g}-{end_hz:g} Hz"

    def overlap_text(self, series):
        displayed_rows = [
            row for row in self.profile.rows
            if row["frequency_hz"] <= 500.0
        ]
        overlap_ranges = []
        for first_index, (first_label, first_key, _color, _dash) in enumerate(series):
            for second_label, second_key, _color, _dash in series[first_index + 1:]:
                intervals = []
                start_hz = None
                end_hz = None
                for row in displayed_rows:
                    overlaps = (
                        abs(row[first_key] - row[second_key])
                        <= self.OVERLAP_TOLERANCE_MT
                    )
                    if overlaps and start_hz is None:
                        start_hz = row["frequency_hz"]
                    if overlaps:
                        end_hz = row["frequency_hz"]
                    elif start_hz is not None:
                        intervals.append(self.format_frequency_range(start_hz, end_hz))
                        start_hz = None
                        end_hz = None
                if start_hz is not None:
                    intervals.append(self.format_frequency_range(start_hz, end_hz))
                if intervals:
                    overlap_ranges.append(
                        f"{first_label} + {second_label}: {', '.join(intervals)}"
                    )
        return "Overlaps: " + " | ".join(overlap_ranges) if overlap_ranges else ""

    def draw_plot(self):
        self.delete("all")
        width = max(50, int(self.winfo_width()))
        height = max(50, int(self.winfo_height()))
        left, right, top, bottom = 62, width - 24, 42, height - 48

        self.create_text(
            width / 2,
            19,
            text="Predicted Maximum Corrected Sinusoidal Field vs Frequency",
            fill="#222222",
            font=("Segoe UI", -14, "bold"),
        )

        if self.profile is None:
            self.create_text(
                width / 2,
                height / 2,
                text="No dynamic calibration profile loaded",
                fill="#6C757D",
                font=("Segoe UI", -14),
            )
            return

        series = self.SERIES[self.mode]
        y_values = [
            row[key]
            for _label, key, _color, _dash in series
            for row in self.profile.rows
            if row["frequency_hz"] <= 500.0
        ]
        y_max = max(5.0, math.ceil(max(y_values) / 5.0) * 5.0)
        plot_w = max(1, right - left)
        plot_h = max(1, bottom - top)

        for tick in range(0, 501, 100):
            x = left + (tick / 500.0) * plot_w
            self.create_line(x, top, x, bottom, fill="#E4E7EB")
            self.create_text(x, bottom + 18, text=str(tick), fill="#555555", font=("Segoe UI", -10))

        y_step = 5.0 if y_max <= 30 else 10.0
        tick = 0.0
        while tick <= y_max + 1e-9:
            y = bottom - (tick / y_max) * plot_h
            self.create_line(left, y, right, y, fill="#E4E7EB")
            self.create_text(left - 8, y, text=f"{tick:g}", fill="#555555", anchor="e", font=("Segoe UI", -10))
            tick += y_step

        self.create_line(left, top, left, bottom, fill="#666666", width=1)
        self.create_line(left, bottom, right, bottom, fill="#666666", width=1)
        self.create_text(width / 2, height - 14, text="Frequency (Hz)", fill="#333333", font=("Segoe UI", -11))
        self.create_text(18, (top + bottom) / 2, text="mT", fill="#333333", font=("Segoe UI", -11, "bold"))

        overlap_summary = self.overlap_text(series)
        if overlap_summary:
            self.create_text(
                right,
                top + 13,
                text=overlap_summary,
                fill="#555555",
                anchor="ne",
                font=("Segoe UI", -10, "bold"),
            )

        for series_index, (label, key, color, dash_pattern) in enumerate(series):
            points = []
            for row in self.profile.rows:
                hz = min(500.0, row["frequency_hz"])
                if row["frequency_hz"] > 500.0:
                    continue
                x = left + (hz / 500.0) * plot_w
                y = bottom - (row[key] / y_max) * plot_h
                points.extend((x, y))
            if len(points) >= 4:
                line_options = {"fill": color, "width": 4}
                if dash_pattern is not None:
                    line_options["dash"] = dash_pattern
                self.create_line(*points, **line_options)
            legend_x = left + series_index * 152
            legend_options = {"fill": color, "width": 4}
            if dash_pattern is not None:
                legend_options["dash"] = dash_pattern
            self.create_line(legend_x, top - 14, legend_x + 22, top - 14, **legend_options)
            self.create_text(legend_x + 28, top - 14, text=label, fill="#333333", anchor="w", font=("Segoe UI", -10, "bold"))


class MagneticControlSystem(ctk.CTk):
    def __init__(self):
        super().__init__()

        self.title("Magnetic Control System")
        self.geometry("1450x820")
        ctk.set_appearance_mode("Light")

        # Backend managers
        self.mag = MagneticControllerLib()
        self.hardware = HardwareManager(self.mag)
        self.basic_control = BasicCommandManager(self.mag)
        self.keyboard_control = KeyboardControlManager(self.mag)
        self.dualsense = DualSenseManager(self.mag, self.current_calibration_values)
        self.visualization = None

        # UI state
        self.key_widgets = {}
        self.drivers_enabled = False
        self.basic_field_command_mode = None
        self.keyboard_adjust_active = {}
        self.keyboard_adjust_last_time = time.time()

        # Main layout
        self.grid_columnconfigure(0, weight=0)
        self.grid_columnconfigure(1, weight=1)
        self.grid_rowconfigure(0, weight=1)

        self.setup_persistent_left_panel()
        self.setup_main_tabs()
        self.load_default_dynamic_calibration_profile()

        self.bind_all("<KeyPress>", self.on_key_press)
        self.bind_all("<KeyRelease>", self.on_key_release)
        self.protocol("WM_DELETE_WINDOW", self.on_close)

        self.animate()
        self.poll_live_field()
        self.poll_dual_sense()
        self.poll_keyboard_adjustments()

    # ============================================================
    # LEFT PANEL / MAIN TABS
    # ============================================================
    def setup_persistent_left_panel(self):
        self.left_panel_width = 370
        self.canvas_width = 350
        self.canvas_height = self.canvas_width

        self.frame_left = ctk.CTkFrame(
            self,
            width=self.left_panel_width,
            corner_radius=10,
            fg_color="#F8F8F8",
        )
        self.frame_left.grid(row=0, column=0, sticky="ns", padx=(20, 14), pady=10)
        self.frame_left.grid_propagate(False)

        self.lbl_vis = ctk.CTkLabel(
            self.frame_left,
            text="Live Visualization",
            font=("Arial", 22, "bold"),
        )
        self.lbl_vis.pack(pady=(14, 6))

        self.visualization_square = ctk.CTkFrame(
            self.frame_left,
            width=self.canvas_width,
            height=self.canvas_height,
            fg_color="transparent",
        )
        self.visualization_square.pack(padx=8, pady=(0, 8))
        self.visualization_square.pack_propagate(False)

        self.canvas = ctk.CTkCanvas(
            self.visualization_square,
            bg="white",
            highlightthickness=1,
            highlightbackground="black",
        )
        self.canvas.place(x=0, y=0, relwidth=1, relheight=1)

        self.visualization = VisualizationManager(
            canvas=self.canvas,
            canvas_width=self.canvas_width,
            canvas_height=self.canvas_height,
        )
        self.canvas.bind(
            "<Configure>",
            lambda event: self.visualization.resize(event.width, event.height),
        )

        ports = self.hardware.get_ports()

        self.port_option = ctk.CTkOptionMenu(
            self.frame_left,
            values=ports,
            width=self.canvas_width,
        )
        self.port_option.pack(padx=8, pady=(0, 6))

        self.btn_refresh_ports = ctk.CTkButton(
            self.frame_left,
            text="Refresh Ports",
            command=self.refresh_ports,
            width=self.canvas_width,
            height=30,
            fg_color="#6c757d",
            hover_color="#5a6268",
        )
        self.btn_refresh_ports.pack(padx=8, pady=(0, 6))

        self.btn_connect = ctk.CTkButton(
            self.frame_left,
            text="Connect",
            command=self.toggle_connection,
            fg_color="gray",
            width=self.canvas_width,
            height=30,
        )
        self.btn_connect.pack(padx=8, pady=(0, 6))

        self.lbl_status = ctk.CTkLabel(
            self.frame_left,
            text="Disconnected",
            text_color="red",
            font=("Arial", 13, "bold"),
        )
        self.lbl_status.pack(pady=(0, 8))

        self.driver_card = ctk.CTkFrame(self.frame_left, corner_radius=10, fg_color="#EFEFEF")
        self.driver_card.pack(padx=8, pady=(0, 8), fill="x")

        ctk.CTkLabel(self.driver_card, text="Motor Drivers", font=("Arial", 15, "bold")).pack(pady=(7, 1))
        self.lbl_driver_status = ctk.CTkLabel(
            self.driver_card,
            text="Enable signal: unknown",
            text_color="red",
            font=("Arial", 13, "bold"),
        )
        self.lbl_driver_status.pack(pady=(0, 6))

        driver_button_row = ctk.CTkFrame(self.driver_card, fg_color="transparent")
        driver_button_row.pack(padx=6, pady=(0, 8), fill="x")
        driver_button_row.grid_columnconfigure(0, weight=1)
        driver_button_row.grid_columnconfigure(1, weight=1)

        self.btn_drivers_on = ctk.CTkButton(
            driver_button_row,
            text="Drivers ON",
            command=self.motor_drivers_on,
            height=30,
            fg_color="#28a745",
            hover_color="#218838",
        )
        self.btn_drivers_on.grid(row=0, column=0, padx=(0, 4), sticky="ew")

        self.btn_drivers_off = ctk.CTkButton(
            driver_button_row,
            text="Drivers OFF",
            command=self.motor_drivers_off,
            height=30,
            fg_color="#dc3545",
            hover_color="#c82333",
        )
        self.btn_drivers_off.grid(row=0, column=1, padx=(4, 0), sticky="ew")

        self.live_field_card = ctk.CTkFrame(self.frame_left, corner_radius=10, fg_color="#EFEFEF")
        self.live_field_card.pack(padx=8, pady=(0, 8), fill="x")

        self.lbl_live_title = ctk.CTkLabel(
            self.live_field_card,
            text="Live TMAG Field",
            font=("Arial", 15, "bold"),
        )
        self.lbl_live_title.pack(pady=(7, 2))

        self.lbl_live_b = ctk.CTkLabel(
            self.live_field_card,
            text="X=0.000 | Y=0.000 | Z=0.000 mT",
            font=("Consolas", 12),
        )
        self.lbl_live_b.pack(pady=(1, 1))

        self.lbl_live_mag = ctk.CTkLabel(
            self.live_field_card,
            text="|B|=0.000 mT | rate=0 Hz",
            font=("Consolas", 12),
        )
        self.lbl_live_mag.pack(pady=(1, 5))

        self.log_button_row = ctk.CTkFrame(self.live_field_card, fg_color="transparent")
        self.log_button_row.pack(padx=6, pady=(0, 6), fill="x")
        self.log_button_row.grid_columnconfigure(0, weight=1)
        self.log_button_row.grid_columnconfigure(1, weight=1)

        self.btn_start_log = ctk.CTkButton(
            self.log_button_row,
            text="Start CSV",
            command=self.start_field_log,
            height=30,
            fg_color="#1a5c28",
            hover_color="#144a20",
        )
        self.btn_start_log.grid(row=0, column=0, padx=(0, 4), sticky="ew")

        self.btn_stop_log = ctk.CTkButton(
            self.log_button_row,
            text="Stop CSV",
            command=self.stop_field_log,
            height=30,
            fg_color="#6c757d",
            hover_color="#5a6268",
        )
        self.btn_stop_log.grid(row=0, column=1, padx=(4, 0), sticky="ew")

        self.lbl_log_status = ctk.CTkLabel(
            self.live_field_card,
            text="CSV: not logging",
            font=("Arial", 11),
            text_color="gray",
            wraplength=self.canvas_width - 20,
        )
        self.lbl_log_status.pack(pady=(0, 7))

    def setup_main_tabs(self):
        self.tab_container = ctk.CTkFrame(
            self,
            fg_color="#D9D9D9",
            corner_radius=10,
        )
        self.tab_container.grid(row=0, column=1, sticky="nsew", padx=(0, 20), pady=10)
        self.tab_container.grid_columnconfigure(0, weight=1)
        self.tab_container.grid_rowconfigure(1, weight=1)

        self.title_card = ctk.CTkFrame(self.tab_container, fg_color="#EFEFEF", corner_radius=10)
        self.title_card.grid(row=0, column=0, sticky="ew", padx=15, pady=(10, 0))
        self.lbl_main_title = ctk.CTkLabel(self.title_card, text="Control Methods", font=("Arial", 24, "bold"))
        self.lbl_main_title.pack(pady=8)

        self.tabview = ctk.CTkTabview(
            self.tab_container,
            segmented_button_fg_color="#c8e6c9",
            segmented_button_selected_color="#1a5c28",
            segmented_button_selected_hover_color="#144a20",
        )
        self.tabview.grid(row=1, column=0, sticky="nsew", padx=15, pady=10)

        self.tabview.add("Basic")
        self.tabview.add("Dynamic Calibration")
        self.tabview.add("Keyboard")
        self.tabview.add("DualSense")
        self.tabview.add("Magnetic Field Measurements")
        self.tabview.set("Basic")

        self.setup_control_basic_tab()
        self.setup_dynamic_calibration_tab()
        self.setup_keyboard_ui()
        self.setup_dual_sense_tab()
        self.setup_measurement_tab()

    # ============================================================
    # BASIC CONTROL TAB
    # ============================================================
    def setup_control_basic_tab(self):
        self.tab_basic = self.tabview.tab("Basic")
        self.tab_basic.grid_columnconfigure(0, weight=1)
        self.tab_basic.grid_rowconfigure(0, weight=1)

        self.basic_main = ctk.CTkFrame(self.tab_basic, fg_color="transparent")
        self.basic_main.grid(row=0, column=0, sticky="nsew", padx=25, pady=25)
        self.basic_main.grid_columnconfigure(0, weight=1)

        self.basic_controls_card = ctk.CTkFrame(
            self.basic_main,
            fg_color="#EFEFEF",
            corner_radius=12,
        )
        self.basic_controls_card.grid(
            row=0,
            column=0,
            sticky="ew",
            padx=10,
            pady=(0, 20),
            ipadx=15,
            ipady=15,
        )

        self.wave_mode = ctk.StringVar(value="Unidirectional")

        self.wave_type = ctk.CTkSegmentedButton(
            self.basic_controls_card,
            values=["Sinusoid", "Square", "Unidirectional"],
            variable=self.wave_mode,
            width=320,
            command=self.on_basic_mode_change,
        )
        self.wave_type.grid(row=0, column=0, columnspan=6, sticky="w", padx=15, pady=(10, 20))

        self.entry_hz = ctk.CTkEntry(self.basic_controls_card, width=90)
        self.entry_hz.insert(0, "1.0")
        self.entry_hz.grid(row=1, column=0, padx=(15, 5), pady=10, sticky="w")

        ctk.CTkLabel(self.basic_controls_card, text="Hz", font=("Arial", 14)).grid(
            row=1,
            column=1,
            padx=(0, 25),
            pady=10,
            sticky="w",
        )

        self.entry_amp = ctk.CTkEntry(self.basic_controls_card, width=90)
        self.entry_amp.insert(0, "1.0")
        self.entry_amp.grid(row=1, column=2, padx=(0, 5), pady=10, sticky="w")

        ctk.CTkLabel(self.basic_controls_card, text="mT (Amplitude)", font=("Arial", 14)).grid(
            row=1,
            column=3,
            padx=(0, 20),
            pady=10,
            sticky="w",
        )

        self.lbl_basic_limit = ctk.CTkLabel(
            self.basic_controls_card,
            text="",
            font=("Arial", 13, "bold"),
            text_color="#1b6e36",
        )
        self.lbl_basic_limit.grid(row=1, column=4, columnspan=2, padx=(0, 15), pady=10, sticky="w")

        self.lbl_v1 = ctk.CTkLabel(self.basic_controls_card, text="X:", font=("Arial", 14, "bold"))
        self.lbl_v1.grid(row=2, column=0, padx=(15, 5), pady=10, sticky="e")

        self.entry_v1 = ctk.CTkEntry(self.basic_controls_card, width=70)
        self.entry_v1.insert(0, "0")
        self.entry_v1.grid(row=2, column=1, padx=(0, 10), pady=10, sticky="w")

        self.lbl_v2 = ctk.CTkLabel(self.basic_controls_card, text="Y:", font=("Arial", 14, "bold"))
        self.lbl_v2.grid(row=2, column=2, padx=(0, 5), pady=10, sticky="e")

        self.entry_v2 = ctk.CTkEntry(self.basic_controls_card, width=70)
        self.entry_v2.insert(0, "0")
        self.entry_v2.grid(row=2, column=3, padx=(0, 10), pady=10, sticky="w")

        self.lbl_v3 = ctk.CTkLabel(self.basic_controls_card, text="Z:", font=("Arial", 14, "bold"))
        self.lbl_v3.grid(row=2, column=4, padx=(0, 5), pady=10, sticky="e")

        self.entry_v3 = ctk.CTkEntry(self.basic_controls_card, width=70)
        self.entry_v3.insert(0, "1")
        self.entry_v3.grid(row=2, column=5, padx=(0, 10), pady=10, sticky="w")

        self.coord_var = ctk.StringVar(value="Cartesian")

        self.radio_cart = ctk.CTkRadioButton(
            self.basic_controls_card,
            text="Cartesian",
            variable=self.coord_var,
            value="Cartesian",
            command=self.update_coord_labels,
        )
        self.radio_cart.grid(row=3, column=0, columnspan=3, padx=15, pady=(8, 15), sticky="w")

        self.radio_sph = ctk.CTkRadioButton(
            self.basic_controls_card,
            text="Spherical",
            variable=self.coord_var,
            value="Spherical",
            command=self.update_coord_labels,
        )
        self.radio_sph.grid(row=3, column=3, columnspan=3, padx=15, pady=(8, 15), sticky="w")

        self.btn_run = ctk.CTkButton(
            self.basic_controls_card,
            text="RUN",
            command=self.send_basic_command,
            height=45,
            width=220,
            font=("Arial", 16, "bold"),
            fg_color="#28a745",
            hover_color="#218838",
        )
        self.btn_run.grid(row=4, column=0, columnspan=3, padx=15, pady=(10, 10), sticky="w")

        self.btn_stop = ctk.CTkButton(
            self.basic_controls_card,
            text="STOP",
            command=self.send_stop,
            height=45,
            width=220,
            font=("Arial", 16, "bold"),
            fg_color="#dc3545",
            hover_color="#c82333",
        )
        self.btn_stop.grid(row=4, column=3, columnspan=3, padx=15, pady=(10, 10), sticky="w")

        self.lbl_basic_status = ctk.CTkLabel(
            self.basic_controls_card,
            text="Field command: idle",
            font=("Arial", 13, "bold"),
            text_color="gray",
        )
        self.lbl_basic_status.grid(row=5, column=0, columnspan=6, padx=15, pady=(2, 10), sticky="w")

        self.setup_calibration_ui()
        for entry in (self.entry_hz, self.entry_amp, self.entry_v1, self.entry_v2, self.entry_v3):
            entry.bind("<KeyRelease>", self.schedule_basic_limit_update)
            entry.bind("<<Paste>>", self.schedule_basic_limit_update)
        self.update_basic_calibrated_limit()

    def setup_calibration_ui(self):
        self.cal_frame = ctk.CTkFrame(
            self.basic_main,
            corner_radius=12,
            fg_color="#EFEFEF",
        )
        self.cal_frame.grid(row=1, column=0, sticky="ew", padx=10, pady=10, ipadx=15, ipady=15)

        ctk.CTkLabel(
            self.cal_frame,
            text="Hardware Calibration Factors (Amps per 1 mT)",
            font=("Arial", 13, "bold"),
        ).grid(row=0, column=0, columnspan=8, pady=(0, 12), sticky="w")

        ctk.CTkLabel(self.cal_frame, text="X+ :").grid(row=1, column=0, padx=5, pady=6)
        self.cal_xP = ctk.CTkEntry(self.cal_frame, width=65)
        self.cal_xP.insert(0, DEFAULT_CALIBRATION["xP"])
        self.cal_xP.grid(row=1, column=1, padx=(0, 10), pady=6)

        ctk.CTkLabel(self.cal_frame, text="X- :").grid(row=1, column=2, padx=5, pady=6)
        self.cal_xM = ctk.CTkEntry(self.cal_frame, width=65)
        self.cal_xM.insert(0, DEFAULT_CALIBRATION["xM"])
        self.cal_xM.grid(row=1, column=3, padx=(0, 20), pady=6)

        ctk.CTkLabel(self.cal_frame, text="Y+ :").grid(row=2, column=0, padx=5, pady=6)
        self.cal_yP = ctk.CTkEntry(self.cal_frame, width=65)
        self.cal_yP.insert(0, DEFAULT_CALIBRATION["yP"])
        self.cal_yP.grid(row=2, column=1, padx=(0, 10), pady=6)

        ctk.CTkLabel(self.cal_frame, text="Y- :").grid(row=2, column=2, padx=5, pady=6)
        self.cal_yM = ctk.CTkEntry(self.cal_frame, width=65)
        self.cal_yM.insert(0, DEFAULT_CALIBRATION["yM"])
        self.cal_yM.grid(row=2, column=3, padx=(0, 20), pady=6)

        ctk.CTkLabel(self.cal_frame, text="Z :").grid(row=1, column=4, padx=5, pady=6)
        self.cal_z = ctk.CTkEntry(self.cal_frame, width=65)
        self.cal_z.insert(0, DEFAULT_CALIBRATION["z"])
        self.cal_z.grid(row=1, column=5, padx=(0, 20), pady=6)

        self.btn_update_cal = ctk.CTkButton(
            self.cal_frame,
            text="Push Calibration to Teensy",
            command=self.push_calibration,
            height=30,
            fg_color="#17a2b8",
            hover_color="#138496",
        )
        self.btn_update_cal.grid(row=2, column=4, columnspan=3, padx=5, pady=6, sticky="w")
        for entry in (self.cal_xP, self.cal_xM, self.cal_yP, self.cal_yM, self.cal_z):
            entry.bind("<KeyRelease>", self.schedule_basic_limit_update)
            entry.bind("<<Paste>>", self.schedule_basic_limit_update)

    # ============================================================
    # DYNAMIC CALIBRATION TAB
    # ============================================================
    def setup_dynamic_calibration_tab(self):
        self.tab_dynamic = self.tabview.tab("Dynamic Calibration")
        self.tab_dynamic.grid_columnconfigure(0, weight=1)
        self.tab_dynamic.grid_rowconfigure(1, weight=1)

        header = ctk.CTkFrame(self.tab_dynamic, fg_color="#EFEFEF", corner_radius=8)
        header.grid(row=0, column=0, sticky="ew", padx=18, pady=(16, 10))
        header.grid_columnconfigure(0, weight=1)

        ctk.CTkLabel(header, text="Dynamic Calibration", font=("Arial", 23, "bold")).grid(
            row=0, column=0, padx=14, pady=(10, 4), sticky="w"
        )
        self.lbl_dynamic_profile = ctk.CTkLabel(
            header,
            text="No profile loaded",
            font=("Arial", 13, "bold"),
            text_color="gray",
        )
        self.lbl_dynamic_profile.grid(row=1, column=0, padx=14, pady=(0, 10), sticky="w")

        buttons = ctk.CTkFrame(header, fg_color="transparent")
        buttons.grid(row=0, column=1, rowspan=2, padx=14, pady=10, sticky="e")
        ctk.CTkButton(
            buttons,
            text="IMPORT PROFILE CSV",
            command=self.import_dynamic_calibration_profile,
            width=185,
            height=36,
            fg_color="#17a2b8",
            hover_color="#138496",
            font=("Arial", 12, "bold"),
        ).grid(row=0, column=0, padx=(0, 8))
        ctk.CTkButton(
            buttons,
            text="CLEAR",
            command=self.clear_dynamic_calibration_profile,
            width=82,
            height=36,
            fg_color="#6c757d",
            hover_color="#5a6268",
            font=("Arial", 12, "bold"),
        ).grid(row=0, column=1)

        plot_card = ctk.CTkFrame(self.tab_dynamic, fg_color="#F6F6F6", corner_radius=8)
        plot_card.grid(row=1, column=0, sticky="nsew", padx=18, pady=(0, 16))
        plot_card.grid_columnconfigure(0, weight=1)
        plot_card.grid_rowconfigure(1, weight=1)

        self.dynamic_plot_mode = ctk.StringVar(value="Rotating Planes")
        ctk.CTkSegmentedButton(
            plot_card,
            values=["Rotating Planes", "Physical Axes"],
            variable=self.dynamic_plot_mode,
            command=self.update_dynamic_calibration_plot,
            width=280,
        ).grid(row=0, column=0, padx=14, pady=(12, 8), sticky="w")

        self.dynamic_limit_plot = DynamicLimitPlotCanvas(plot_card)
        self.dynamic_limit_plot.grid(row=1, column=0, sticky="nsew", padx=14, pady=(0, 14))

    def load_default_dynamic_calibration_profile(self):
        path = bundled_resource_path(DEFAULT_DYNAMIC_PROFILE_RESOURCE)
        if not path.exists():
            self.lbl_dynamic_profile.configure(
                text="No bundled dynamic calibration profile found.",
                text_color="red",
            )
            return
        try:
            profile = self.mag.load_dynamic_calibration_profile(path)
        except Exception as exc:
            self.lbl_dynamic_profile.configure(text=f"Default profile failed: {exc}", text_color="red")
            return
        if not profile.matches_static_calibration(self.current_calibration_values()):
            self.mag.clear_dynamic_calibration_profile()
            self.lbl_dynamic_profile.configure(
                text="Default profile skipped: static calibration factors do not match.",
                text_color="red",
            )
            return

        self.lbl_dynamic_profile.configure(
            text=(
                f"Loaded default: {path.name} | {profile.min_frequency_hz:g}-"
                f"{profile.max_frequency_hz:g} Hz | sinusoidal correction active"
            ),
            text_color="#1b6e36",
        )
        self.dynamic_limit_plot.set_profile(profile, self.dynamic_plot_mode.get())
        self.update_basic_calibrated_limit()

    def import_dynamic_calibration_profile(self):
        path = filedialog.askopenfilename(
            title="Import dynamic calibration profile",
            filetypes=[("Dynamic calibration CSV", "*.csv"), ("All files", "*.*")],
        )
        if not path:
            return
        try:
            profile = self.mag.load_dynamic_calibration_profile(path)
        except Exception as exc:
            self.lbl_dynamic_profile.configure(text=f"Profile import failed: {exc}", text_color="red")
            return
        if not profile.matches_static_calibration(self.current_calibration_values()):
            self.mag.clear_dynamic_calibration_profile()
            self.lbl_dynamic_profile.configure(
                text="Profile import failed: static calibration factors do not match.",
                text_color="red",
            )
            return

        filename = Path(path).name
        self.lbl_dynamic_profile.configure(
            text=(
                f"Loaded: {filename} | {profile.min_frequency_hz:g}-"
                f"{profile.max_frequency_hz:g} Hz | sinusoidal correction active"
            ),
            text_color="#1b6e36",
        )
        self.dynamic_limit_plot.set_profile(profile, self.dynamic_plot_mode.get())
        self.update_basic_calibrated_limit()

    def clear_dynamic_calibration_profile(self):
        self.mag.clear_dynamic_calibration_profile()
        self.lbl_dynamic_profile.configure(text="No profile loaded", text_color="gray")
        self.dynamic_limit_plot.set_profile(None, self.dynamic_plot_mode.get())
        self.update_basic_calibrated_limit()

    def update_dynamic_calibration_plot(self, _selection=None):
        self.dynamic_limit_plot.set_profile(
            self.mag.get_dynamic_calibration_profile(),
            self.dynamic_plot_mode.get(),
        )

    def current_calibration_values(self):
        return {
            "xP": self.cal_xP.get(),
            "xM": self.cal_xM.get(),
            "yP": self.cal_yP.get(),
            "yM": self.cal_yM.get(),
            "z": self.cal_z.get(),
        }

    # ============================================================
    # KEYBOARD TAB
    # ============================================================
    def setup_keyboard_ui(self):
        self.tab_keyboard = self.tabview.tab("Keyboard")
        self.tab_keyboard.grid_columnconfigure(0, weight=1)
        self.tab_keyboard.grid_rowconfigure(0, weight=1)

        self.kb_main = ctk.CTkFrame(self.tab_keyboard, fg_color="transparent")
        self.kb_main.grid(row=0, column=0, sticky="nsew", padx=20, pady=16)
        self.kb_main.grid_columnconfigure(0, weight=1)

        self.kb_status_frame = ctk.CTkFrame(self.kb_main, corner_radius=12, fg_color="#EFEFEF")
        self.kb_status_frame.grid(row=0, column=0, sticky="ew", padx=6, pady=(0, 12), ipadx=10, ipady=10)

        self.lbl_kb_title = ctk.CTkLabel(self.kb_status_frame, text="Keyboard", font=("Arial", 24, "bold"))
        self.lbl_kb_title.pack(pady=(4, 3))

        self.lbl_kb_status = ctk.CTkLabel(
            self.kb_status_frame,
            text="Current Command: Stopped",
            font=("Arial", 16, "bold"),
            text_color="gray",
        )
        self.lbl_kb_status.pack(pady=(0, 4))

        self.lbl_kb_info = ctk.CTkLabel(
            self.kb_status_frame,
            text="Click/press W A S D Z X once to toggle motion. SPACE stops. T/Y change mT, O/P change Hz.",
            font=("Arial", 13),
            text_color="gray",
        )
        self.lbl_kb_info.pack(pady=(0, 4))

        self.kb_controls = ctk.CTkFrame(self.kb_main, corner_radius=12, fg_color="#EFEFEF")
        self.kb_controls.grid(row=1, column=0, sticky="ew", padx=6, pady=(0, 10), ipadx=10, ipady=10)

        ctk.CTkLabel(self.kb_controls, text="Rotation Frequency:", font=("Arial", 14, "bold")).grid(
            row=0,
            column=0,
            padx=(20, 5),
            pady=12,
            sticky="w",
        )

        self.entry_kb_hz = ctk.CTkEntry(self.kb_controls, width=90)
        self.entry_kb_hz.insert(0, "10.0")
        self.entry_kb_hz.grid(row=0, column=1, padx=(0, 5), pady=12)

        ctk.CTkLabel(self.kb_controls, text="Hz", font=("Arial", 14)).grid(row=0, column=2, padx=(0, 35), pady=12, sticky="w")

        ctk.CTkLabel(self.kb_controls, text="Field Strength:", font=("Arial", 14, "bold")).grid(
            row=0,
            column=3,
            padx=(5, 5),
            pady=12,
            sticky="w",
        )

        self.entry_kb_amp = ctk.CTkEntry(self.kb_controls, width=90)
        self.entry_kb_amp.insert(0, "5.0")
        self.entry_kb_amp.grid(row=0, column=4, padx=(0, 5), pady=12)

        ctk.CTkLabel(self.kb_controls, text="mT", font=("Arial", 14)).grid(row=0, column=5, padx=(0, 20), pady=12, sticky="w")

        self.kb_directions_frame = ctk.CTkFrame(self.kb_main, fg_color="transparent")
        self.kb_directions_frame.grid(row=2, column=0, sticky="ew", padx=20, pady=(0, 6))

        ctk.CTkLabel(
            self.kb_directions_frame,
            text="Directions",
            font=("Arial", 15, "bold"),
            text_color="#555555",
        ).pack(anchor="w", pady=(0, 2))

        directions_text = (
            "W drives forward: creates rotation in the YZ plane\n"
            "S drives backward: creates rotation in the YZ plane\n"
            "A drives left: creates rotation in the XZ plane\n"
            "D drives right: creates rotation in the XZ plane\n"
            "Z rotates counterclockwise: creates rotation in the XY plane\n"
            "X rotates clockwise: creates rotation in the XY plane\n\n"
            "T/Y: mT up/down by 0.1; hold >1 s for 1 mT/s\n"
            "O/P: Hz up/down by 1; hold >1 s for 5 Hz/s; hold >5 s for 20 Hz/s"
        )

        self.lbl_kb_directions = ctk.CTkLabel(
            self.kb_directions_frame,
            text=directions_text,
            font=("Arial", 13),
            justify="left",
            text_color="#6F6F6F",
        )
        self.lbl_kb_directions.pack(anchor="w")

        self.kb_command_area = ctk.CTkFrame(self.kb_main, fg_color="transparent")
        self.kb_command_area.grid(row=3, column=0, sticky="n", pady=(4, 0))

        self.move_frame = ctk.CTkFrame(self.kb_command_area, width=405, height=285, corner_radius=14, fg_color="#F7F7F7")
        self.move_frame.grid(row=0, column=0, padx=10, pady=8)
        self.move_frame.grid_propagate(False)

        ctk.CTkLabel(self.move_frame, text="Move", font=("Arial", 20, "bold")).grid(row=0, column=0, columnspan=3, pady=(12, 14))

        self.rotate_frame = ctk.CTkFrame(self.kb_command_area, width=280, height=205, corner_radius=14, fg_color="#F7F7F7")
        self.rotate_frame.grid(row=0, column=1, padx=10, pady=8)
        self.rotate_frame.grid_propagate(False)

        ctk.CTkLabel(self.rotate_frame, text="Rotate", font=("Arial", 20, "bold")).grid(row=0, column=0, columnspan=2, pady=(12, 14))

        self.stop_frame = ctk.CTkFrame(self.kb_command_area, width=190, height=205, corner_radius=14, fg_color="#F7F7F7")
        self.stop_frame.grid(row=0, column=2, padx=10, pady=8)
        self.stop_frame.grid_propagate(False)

        ctk.CTkLabel(self.stop_frame, text="Stop", font=("Arial", 20, "bold")).pack(pady=(12, 14))

        self.btn_kb_stop = ctk.CTkButton(
            self.stop_frame,
            text="STOP",
            command=self.keyboard_stop,
            width=150,
            height=80,
            font=("Arial", 24, "bold"),
            corner_radius=12,
            fg_color="#dc3545",
            hover_color="#c82333",
        )
        self.btn_kb_stop.pack(pady=(0, 10))

        self.lbl_stop_hint = ctk.CTkLabel(self.stop_frame, text="SPACE also stops", font=("Arial", 13), text_color="gray")
        self.lbl_stop_hint.pack()

        self.key_widgets["w"] = self.create_key_button(self.move_frame, "W", lambda: self.start_keyboard_command("w"))
        self.key_widgets["a"] = self.create_key_button(self.move_frame, "A", lambda: self.start_keyboard_command("a"))
        self.key_widgets["s"] = self.create_key_button(self.move_frame, "S", lambda: self.start_keyboard_command("s"))
        self.key_widgets["d"] = self.create_key_button(self.move_frame, "D", lambda: self.start_keyboard_command("d"))
        self.key_widgets["z"] = self.create_key_button(self.rotate_frame, "Z", lambda: self.start_keyboard_command("z"))
        self.key_widgets["x"] = self.create_key_button(self.rotate_frame, "X", lambda: self.start_keyboard_command("x"))

        self.key_widgets["w"].grid(row=1, column=1, padx=8, pady=6)
        self.key_widgets["a"].grid(row=2, column=0, padx=8, pady=6)
        self.key_widgets["s"].grid(row=2, column=1, padx=8, pady=6)
        self.key_widgets["d"].grid(row=2, column=2, padx=8, pady=6)
        self.key_widgets["z"].grid(row=1, column=0, padx=8, pady=6)
        self.key_widgets["x"].grid(row=1, column=1, padx=8, pady=6)

    def create_key_button(self, parent, key_text, command):
        return ctk.CTkButton(
            parent,
            text=key_text,
            command=command,
            width=115,
            height=85,
            corner_radius=12,
            fg_color="#D9D9D9",
            hover_color="#C8C8C8",
            text_color="black",
            font=("Arial", 28, "bold"),
        )

    # ============================================================
    # DUALSENSE TAB
    # ============================================================
    def setup_dual_sense_tab(self):
        self.tab_ds = self.tabview.tab("DualSense")
        self.tab_ds.grid_columnconfigure(0, weight=1)
        self.tab_ds.grid_rowconfigure(0, weight=1)

        self.ds_main = ctk.CTkScrollableFrame(self.tab_ds, fg_color="transparent")
        self.ds_main.grid(row=0, column=0, sticky="nsew", padx=25, pady=25)
        self.ds_main.grid_columnconfigure(0, weight=1)

        self.ds_status_card = ctk.CTkFrame(self.ds_main, corner_radius=12, fg_color="#EFEFEF")
        self.ds_status_card.grid(row=0, column=0, sticky="ew", padx=10, pady=(0, 16), ipadx=15, ipady=15)

        ctk.CTkLabel(self.ds_status_card, text="DualSense", font=("Arial", 24, "bold")).pack(pady=(5, 8))

        self.lbl_ds_connection = ctk.CTkLabel(self.ds_status_card, text="Controller: Not connected", font=("Arial", 15, "bold"), text_color="red")
        self.lbl_ds_connection.pack(pady=(0, 4))

        self.lbl_ds_output = ctk.CTkLabel(self.ds_status_card, text="Output: OFF", font=("Arial", 15, "bold"), text_color="gray")
        self.lbl_ds_output.pack(pady=(0, 4))

        self.lbl_ds_mode = ctk.CTkLabel(self.ds_status_card, text="Mode: Unidirectional / Static", font=("Arial", 15))
        self.lbl_ds_mode.pack(pady=(0, 4))

        self.lbl_ds_values = ctk.CTkLabel(self.ds_status_card, text="Amp: 5.0 mT | Freq: 0.00 Hz | Max Freq: 20.0 Hz", font=("Arial", 15))
        self.lbl_ds_values.pack(pady=(0, 4))

        self.lbl_ds_vector = ctk.CTkLabel(self.ds_status_card, text="Vector: X=1.00, Y=0.00, Z=0.00 | θ=0.0°", font=("Arial", 15))
        self.lbl_ds_vector.pack(pady=(0, 4))

        self.lbl_ds_rotation = ctk.CTkLabel(self.ds_status_card, text="Rotation: CW / Normal", font=("Arial", 15))
        self.lbl_ds_rotation.pack(pady=(0, 8))

        self.ds_button_card = ctk.CTkFrame(self.ds_main, corner_radius=12, fg_color="#EFEFEF")
        self.ds_button_card.grid(row=1, column=0, sticky="ew", padx=10, pady=(0, 16), ipadx=15, ipady=15)

        self.btn_ds_connect = ctk.CTkButton(
            self.ds_button_card,
            text="Connect Controller",
            command=self.connect_dual_sense,
            width=220,
            height=40,
            fg_color="#1a5c28",
            hover_color="#144a20",
            font=("Arial", 14, "bold"),
        )
        self.btn_ds_connect.grid(row=0, column=0, padx=15, pady=12)

        self.btn_ds_stop = ctk.CTkButton(
            self.ds_button_card,
            text="STOP FIELD",
            command=self.dual_sense_stop,
            width=220,
            height=40,
            fg_color="#dc3545",
            hover_color="#c82333",
            font=("Arial", 14, "bold"),
        )
        self.btn_ds_stop.grid(row=0, column=1, padx=15, pady=12)

        self.btn_ds_reset = ctk.CTkButton(
            self.ds_button_card,
            text="Reset Controller Values",
            command=self.reset_dual_sense_values,
            width=220,
            height=40,
            fg_color="#6c757d",
            hover_color="#5a6268",
            font=("Arial", 14, "bold"),
        )
        self.btn_ds_reset.grid(row=0, column=2, padx=15, pady=12)

        instructions = (
            "X: Toggle field ON/OFF\n"
            "Triangle: Unidirectional/static field\n"
            "Circle: Sinusoidal wave\n"
            "Square: Square wave\n\n"
            "Left stick: Travel direction in rotating modes; field direction in static mode\n"
            "Right stick up/down: Raise/lower elevation gradually; R3 returns to level\n\n"
            "R2: Forward throttle | L2: Brake, then reverse throttle\n"
            "R1/L1: Increase/decrease max frequency; hold to accelerate adjustment\n"
            "D-pad up/down: Increase/decrease field magnitude; hold to accelerate adjustment\n"
            "D-pad right/left: CW / CCW rotation orientation\n\n"
            "Rumble: begins at 80% of the current field limit or selected max frequency"
        )

        self.lbl_ds_instructions = ctk.CTkLabel(self.ds_main, text=instructions, font=("Arial", 14), justify="left", text_color="#555555")
        self.lbl_ds_instructions.grid(row=2, column=0, sticky="w", padx=20, pady=10)

    # ============================================================
    # MAGNETIC FIELD MEASUREMENTS TAB
    # ============================================================
    def setup_measurement_tab(self):
        self.tab_measure = self.tabview.tab("Magnetic Field Measurements")
        self.tab_measure.grid_columnconfigure(0, weight=1)
        self.tab_measure.grid_rowconfigure(1, weight=1)

        header = ctk.CTkFrame(self.tab_measure, fg_color="#EFEFEF", corner_radius=12)
        header.grid(row=0, column=0, sticky="ew", padx=18, pady=(16, 8))
        header.grid_columnconfigure(0, weight=1)
        header.grid_columnconfigure(1, weight=0)

        ctk.CTkLabel(header, text="Magnetic Field Measurements", font=("Arial", 24, "bold")).grid(
            row=0, column=0, padx=12, pady=(8, 2), sticky="w"
        )
        self.lbl_measure_rate = ctk.CTkLabel(
            header,
            text="Rate: 0 Hz | Target: 5000 Hz | Bad packets: 0 | Window: 5 s | Y-axis: ±25 mT",
            font=("Arial", 13, "bold"),
            text_color="#1a5c28",
        )
        self.lbl_measure_rate.grid(row=1, column=0, padx=12, pady=(0, 8), sticky="w")

        button_frame = ctk.CTkFrame(header, fg_color="transparent")
        button_frame.grid(row=0, column=1, rowspan=2, padx=12, pady=8, sticky="e")
        self.btn_measure_start = ctk.CTkButton(
            button_frame,
            text="START RECORDING",
            command=self.start_field_log,
            width=180,
            height=36,
            fg_color="#1a5c28",
            hover_color="#144a20",
            font=("Arial", 13, "bold"),
        )
        self.btn_measure_start.grid(row=0, column=0, padx=4)
        self.btn_measure_stop = ctk.CTkButton(
            button_frame,
            text="STOP RECORDING",
            command=self.stop_field_log,
            width=180,
            height=36,
            fg_color="#6c757d",
            hover_color="#5a6268",
            font=("Arial", 13, "bold"),
        )
        self.btn_measure_stop.grid(row=0, column=1, padx=4)

        diag_frame = ctk.CTkFrame(header, fg_color="transparent")
        diag_frame.grid(row=2, column=0, columnspan=2, padx=12, pady=(0, 8), sticky="ew")
        diag_frame.grid_columnconfigure(2, weight=1)

        self.btn_diag_read = ctk.CTkButton(
            diag_frame,
            text="READ FIRMWARE DIAG",
            command=self.read_firmware_diag,
            width=180,
            height=30,
            fg_color="#17a2b8",
            hover_color="#138496",
            font=("Arial", 12, "bold"),
        )
        self.btn_diag_read.grid(row=0, column=0, padx=(0, 6), sticky="w")

        self.btn_diag_reset = ctk.CTkButton(
            diag_frame,
            text="RESET DIAG",
            command=self.reset_firmware_diag,
            width=120,
            height=30,
            fg_color="#6c757d",
            hover_color="#5a6268",
            font=("Arial", 12, "bold"),
        )
        self.btn_diag_reset.grid(row=0, column=1, padx=(0, 10), sticky="w")

        self.lbl_diag_status = ctk.CTkLabel(
            diag_frame,
            text="Firmware diag: not read",
            font=("Consolas", 11),
            text_color="gray",
            justify="left",
            wraplength=720,
        )
        self.lbl_diag_status.grid(row=0, column=2, sticky="ew")

        graph_card = ctk.CTkFrame(self.tab_measure, fg_color="#ffffff", corner_radius=10)
        graph_card.grid(row=1, column=0, sticky="nsew", padx=18, pady=(0, 16))
        graph_card.grid_columnconfigure(0, weight=1)
        graph_card.grid_rowconfigure(0, weight=1)
        graph_card.grid_rowconfigure(1, weight=1)
        graph_card.grid_rowconfigure(2, weight=1)

        self.plot_x = FieldPlotCanvas(graph_card, "X Axis (mT)", line_color="#D84A3A")
        self.plot_y = FieldPlotCanvas(graph_card, "Y Axis (mT)", line_color="#55B846")
        self.plot_z = FieldPlotCanvas(graph_card, "Z Axis (mT)", line_color="#5A63D8")
        self.plot_x.grid(row=0, column=0, sticky="nsew", padx=8, pady=(8, 4))
        self.plot_y.grid(row=1, column=0, sticky="nsew", padx=8, pady=4)
        self.plot_z.grid(row=2, column=0, sticky="nsew", padx=8, pady=(4, 8))

    def update_measurement_plots(self, history):
        if not hasattr(self, "plot_x"):
            return
        self.plot_x.set_data(history, "bx_mT")
        self.plot_y.set_data(history, "by_mT")
        self.plot_z.set_data(history, "bz_mT")

    def read_firmware_diag(self):
        success, result = self.hardware.get_firmware_diagnostics(reset=False)
        if not success:
            self.lbl_diag_status.configure(text=result, text_color="red")
            return

        text = (
            f"missed={result.get('tmag_missed_periods', '?')} | "
            f"late={result.get('tmag_late', '?')} | "
            f"max late={result.get('tmag_max_late_us', '?')} us | "
            f"dac skip={result.get('dac_skipped_for_tmag', '?')} | "
            f"dac max={result.get('dac_max_write_us', '?')} us | "
            f"steps={result.get('steps', '?')} | "
            f"dac/s={result.get('max_dac_hz', '?')}"
        )
        self.lbl_diag_status.configure(text=text, text_color="#1a5c28")

    def reset_firmware_diag(self):
        success, result = self.hardware.get_firmware_diagnostics(reset=True)
        if success:
            self.lbl_diag_status.configure(text="Firmware diag counters reset.", text_color="gray")
        else:
            self.lbl_diag_status.configure(text=result, text_color="red")

    # ============================================================
    # MOTOR DRIVER ENABLE CALLBACKS
    # ============================================================
    def set_driver_ui_state(self, enabled, message=None):
        self.drivers_enabled = bool(enabled)
        if not self.mag.is_connected():
            status = "Enable signal: unknown"
        else:
            status = message or f"Enable signal: {'ON' if self.drivers_enabled else 'OFF'}"
        self.lbl_driver_status.configure(text=status, text_color="#334b60")

    def set_driver_ui_error(self, message):
        self.lbl_driver_status.configure(text=message, text_color="red")

    def motor_drivers_on(self):
        success, message = self.hardware.drivers_on()
        if success:
            self.set_driver_ui_state(True, message)
            if self.basic_field_command_mode is not None:
                self.lbl_basic_status.configure(
                    text=f"Field commanded: {self.basic_field_command_mode}.",
                    text_color="green",
                )
        else:
            self.set_driver_ui_error(message)
        print(message)

    def motor_drivers_off(self):
        success, message = self.hardware.drivers_off()
        if success:
            self.set_driver_ui_state(False, message)
            if self.basic_field_command_mode is not None:
                self.lbl_basic_status.configure(
                    text="Field prepared, but output is disabled. Press Drivers ON to energize.",
                    text_color="#b26a00",
                )
        else:
            self.set_driver_ui_error(message)
        print(message)

    # ============================================================
    # LIVE TMAG FIELD / CSV LOGGING
    # ============================================================
    def poll_live_field(self):
        try:
            field = self.mag.get_latest_coil_field()
            bx = field.get("bx_mT", 0.0)
            by = field.get("by_mT", 0.0)
            bz = field.get("bz_mT", 0.0)
            bmag = field.get("mag_mT", 0.0)
            rate = field.get("sample_rate_hz", 0.0)
            bad = field.get("bad_packets", 0)

            self.lbl_live_b.configure(
                text=f"X={bx:7.3f} | Y={by:7.3f} | Z={bz:7.3f} mT"
            )
            self.lbl_live_mag.configure(
                text=f"|B|={bmag:7.3f} mT | rate={rate:5.0f} Hz"
            )

            if hasattr(self, "lbl_measure_rate"):
                self.lbl_measure_rate.configure(
                    text=f"Rate: {rate:5.0f} Hz | Target: 5000 Hz | Bad packets: {bad} | Window: 5 s | Y-axis: ±25 mT"
                )

            if self.visualization is not None:
                self.visualization.update_measured_field(bx, by, bz)

            history = self.mag.get_coil_field_history()
            if self.tabview.get() == "Magnetic Field Measurements":
                self.update_measurement_plots(history)

            if self.mag.is_logging():
                path = self.mag.get_log_path() or "logging"
                self.lbl_log_status.configure(text=f"CSV: logging → {path}", text_color="green")
            else:
                self.lbl_log_status.configure(text="CSV: not logging", text_color="gray")

        except Exception as e:
            self.lbl_live_mag.configure(text=f"Live field read error: {e}")

        # GUI redraws around 30 Hz; serial logging still runs at full Teensy rate.
        self.after(33, self.poll_live_field)

    def start_field_log(self):
        default_name = f"tmag5170_field_log_{time.strftime('%Y%m%d_%H%M%S')}.csv"
        path = filedialog.asksaveasfilename(
            title="Save TMAG CSV log",
            defaultextension=".csv",
            initialfile=default_name,
            filetypes=[("CSV files", "*.csv"), ("All files", "*.*")],
        )

        if not path:
            return

        try:
            saved_path = self.mag.start_csv_log(path)
            self.lbl_log_status.configure(text=f"CSV: logging → {saved_path}", text_color="green")
        except Exception as e:
            self.lbl_log_status.configure(text=f"CSV start failed: {e}", text_color="red")

    def stop_field_log(self):
        try:
            path = self.mag.stop_csv_log()
            if path:
                self.lbl_log_status.configure(text=f"CSV saved: {path}", text_color="gray")
            else:
                self.lbl_log_status.configure(text="CSV: not logging", text_color="gray")
        except Exception as e:
            self.lbl_log_status.configure(text=f"CSV stop failed: {e}", text_color="red")

    # ============================================================
    # HARDWARE CALLBACKS
    # ============================================================
    def refresh_ports(self):
        ports = self.hardware.get_ports()
        self.port_option.configure(values=ports)
        self.port_option.set(ports[0])

    def toggle_connection(self):
        result = self.hardware.toggle_connection(self.port_option.get())
        self.btn_connect.configure(text=result["button_text"], fg_color=result["button_color"])
        self.lbl_status.configure(text=result["status_text"], text_color=result["status_color"])

        self.set_driver_ui_state(False)

        self.basic_field_command_mode = None
        self.lbl_basic_status.configure(text="Field command: idle", text_color="gray")

        if result["push_calibration"]:
            self.push_calibration()

    def push_calibration(self):
        success, message = self.hardware.push_calibration(
            self.cal_xP.get(),
            self.cal_xM.get(),
            self.cal_yP.get(),
            self.cal_yM.get(),
            self.cal_z.get(),
        )
        print(message)
        profile = self.mag.get_dynamic_calibration_profile()
        if success and profile is not None and not profile.matches_static_calibration(self.current_calibration_values()):
            self.mag.clear_dynamic_calibration_profile()
            self.lbl_dynamic_profile.configure(
                text="Profile cleared: static calibration factors changed.",
                text_color="#b26a00",
            )
            self.dynamic_limit_plot.set_profile(None, self.dynamic_plot_mode.get())
        self.update_basic_calibrated_limit()

    # ============================================================
    # BASIC CONTROL CALLBACKS
    # ============================================================
    def schedule_basic_limit_update(self, _event=None):
        self.after_idle(self.update_basic_calibrated_limit)
        self.after_idle(self.update_basic_visualization)

    def update_basic_visualization(self):
        try:
            if self.coord_var.get() == "Cartesian":
                axis = (
                    float(self.entry_v1.get()),
                    float(self.entry_v2.get()),
                    float(self.entry_v3.get()),
                )
            else:
                axis = self.basic_control.spherical_to_cartesian(
                    float(self.entry_v1.get()),
                    float(self.entry_v2.get()),
                    float(self.entry_v3.get()),
                )
        except ValueError:
            return

        mode = self.wave_mode.get()
        self.visualization.update_state(
            axis=axis,
            is_rotating=(mode != "Unidirectional"),
            mode_label=mode,
        )

    def update_basic_calibrated_limit(self):
        calibration = {
            "xP": self.cal_xP.get(),
            "xM": self.cal_xM.get(),
            "yP": self.cal_yP.get(),
            "yM": self.cal_yM.get(),
            "z": self.cal_z.get(),
        }

        try:
            max_amp = self.basic_control.get_max_calibrated_amplitude(
                coord_mode=self.coord_var.get(),
                v1=self.entry_v1.get(),
                v2=self.entry_v2.get(),
                v3=self.entry_v3.get(),
                mode=self.wave_mode.get(),
                calibration=calibration,
                hz_text=self.entry_hz.get(),
            )
        except (KeyError, TypeError, ValueError):
            self.lbl_basic_limit.configure(text="Max: check values", text_color="gray")
            return

        if max_amp is None:
            self.lbl_basic_limit.configure(text="Max: enter an axis", text_color="gray")
            return

        try:
            requested_amp = abs(float(self.entry_amp.get()))
        except ValueError:
            requested_amp = None

        profile = self.mag.get_dynamic_calibration_profile()
        dynamic_active = self.wave_mode.get() == "Sinusoid" and profile is not None
        label_suffix = " (dynamic)" if dynamic_active else ""
        out_of_range = False
        if dynamic_active:
            try:
                out_of_range = abs(float(self.entry_hz.get())) > profile.max_frequency_hz
            except ValueError:
                out_of_range = False
        if out_of_range:
            label_suffix = f" (profile ends at {profile.max_frequency_hz:g} Hz)"

        if requested_amp is not None and requested_amp > max_amp + 1e-9:
            self.lbl_basic_limit.configure(
                text=f"Max: {max_amp:.2f} mT (clips){label_suffix}",
                text_color="#c62828",
            )
        elif out_of_range:
            self.lbl_basic_limit.configure(
                text=f"Max: {max_amp:.2f} mT{label_suffix}",
                text_color="#b26a00",
            )
        else:
            self.lbl_basic_limit.configure(
                text=f"Max: {max_amp:.2f} mT{label_suffix}",
                text_color="#1b6e36",
            )

    def update_coord_labels(self):
        if self.coord_var.get() == "Cartesian":
            self.lbl_v1.configure(text="X:")
            self.lbl_v2.configure(text="Y:")
            self.lbl_v3.configure(text="Z:")
            self.set_entry(self.entry_v1, "0")
            self.set_entry(self.entry_v2, "0")
            self.set_entry(self.entry_v3, "1")
            self.visualization.update_state(axis=(0, 0, 1), is_rotating=(self.wave_mode.get() != "Unidirectional"), mode_label=self.wave_mode.get())
        else:
            self.lbl_v1.configure(text="R:")
            self.lbl_v2.configure(text="θ (°):")
            self.lbl_v3.configure(text="φ (°):")
            self.set_entry(self.entry_v1, "1")
            self.set_entry(self.entry_v2, "0")
            self.set_entry(self.entry_v3, "0")
            self.visualization.update_state(axis=(0, 0, 1), is_rotating=(self.wave_mode.get() != "Unidirectional"), mode_label=self.wave_mode.get())
        self.update_basic_calibrated_limit()

    def on_basic_mode_change(self, _=None):
        self.update_basic_visualization()
        self.update_basic_calibrated_limit()

    def send_basic_command(self):
        self.update_basic_calibrated_limit()
        if not self.mag.is_connected():
            self.lbl_basic_status.configure(
                text="Field not sent: connect to the Teensy first.",
                text_color="red",
            )
            return

        result = self.basic_control.send_command(
            coord_mode=self.coord_var.get(),
            v1=self.entry_v1.get(),
            v2=self.entry_v2.get(),
            v3=self.entry_v3.get(),
            amp_text=self.entry_amp.get(),
            hz_text=self.entry_hz.get(),
            mode=self.wave_mode.get(),
        )
        self.visualization.update_state(result["axis"], result["is_rotating"], result["mode_label"])
        self.basic_field_command_mode = result["mode_label"]

        if self.drivers_enabled:
            self.lbl_basic_status.configure(
                text=f"Field commanded: {result['mode_label']}.",
                text_color="green",
            )
        else:
            self.lbl_basic_status.configure(
                text="Field prepared, but output is disabled. Press Drivers ON to energize.",
                text_color="#b26a00",
            )

    def send_stop(self):
        result = self.basic_control.stop()
        self.visualization.update_state(self.visualization.visual_axis, result["is_rotating"], result["mode_label"])
        self.basic_field_command_mode = None
        self.lbl_basic_status.configure(text="Field command: stopped", text_color="gray")

    # ============================================================
    # KEYBOARD CALLBACKS
    # ============================================================
    def on_key_press(self, event):
        if self.tabview.get() != "Keyboard":
            return

        focused_widget = self.focus_get()
        if isinstance(focused_widget, ctk.CTkEntry):
            return

        key = event.keysym.lower()

        if key == "space":
            self.keyboard_stop()
            return

        # Keyboard value adjustment shortcuts:
        #   T/Y = mT up/down
        #   O/P = Hz up/down
        if key in ["t", "y", "o", "p"]:
            if key not in self.keyboard_adjust_active:
                self.keyboard_adjust_active[key] = time.time()
                self.apply_keyboard_adjustment(key, initial_press=True)
            return

        if key not in self.keyboard_control.valid_keys():
            return

        self.start_keyboard_command(key)

    def on_key_release(self, event):
        key = event.keysym.lower()
        if key in self.keyboard_adjust_active:
            del self.keyboard_adjust_active[key]

    def poll_keyboard_adjustments(self):
        now = time.time()
        dt = now - self.keyboard_adjust_last_time
        self.keyboard_adjust_last_time = now

        if self.tabview.get() == "Keyboard" and self.keyboard_adjust_active:
            for key, start_time in list(self.keyboard_adjust_active.items()):
                held_s = now - start_time
                self.apply_keyboard_adjustment(key, initial_press=False, dt=dt, held_s=held_s)

        self.after(50, self.poll_keyboard_adjustments)

    def apply_keyboard_adjustment(self, key, initial_press=False, dt=0.0, held_s=0.0):
        if key in ["t", "y"]:
            entry = self.entry_kb_amp
            try:
                value = float(entry.get())
                if not math.isfinite(value): raise ValueError('Non-finite field strength')
            except ValueError:
                self.lbl_kb_status.configure(text="Enter a valid numeric field strength before adjusting.", text_color="red")
                return

            if initial_press:
                delta = 0.1 if key == "t" else -0.1
            else:
                if held_s < 1.0:
                    return
                delta = (1.0 * dt) * (1 if key == "t" else -1)

            value = max(0.0, min(25.0, value + delta))
            self.set_entry(entry, f"{value:.2f}")

        elif key in ["o", "p"]:
            entry = self.entry_kb_hz
            try:
                value = float(entry.get())
                if not math.isfinite(value): raise ValueError('Non-finite frequency')
            except ValueError:
                self.lbl_kb_status.configure(text="Enter a valid numeric frequency before adjusting.", text_color="red")
                return

            if initial_press:
                delta = 1.0 if key == "o" else -1.0
            else:
                if held_s < 1.0:
                    return
                rate = 20.0 if held_s >= 5.0 else 5.0
                delta = (rate * dt) * (1 if key == "o" else -1)

            value = max(0.0, min(500.0, value + delta))
            self.set_entry(entry, f"{value:.2f}")

        # If a keyboard motion is active, resend using updated Hz/mT.
        active_key = self.keyboard_control.active_key
        if active_key is not None:
            result = self.keyboard_control.send_command(active_key, self.entry_kb_amp.get(), self.entry_kb_hz.get())
            self.apply_keyboard_result(result)

    def start_keyboard_command(self, key):
        result = self.keyboard_control.start_or_toggle_command(
            key=key,
            amp_text=self.entry_kb_amp.get(),
            hz_text=self.entry_kb_hz.get(),
        )
        self.apply_keyboard_result(result)

    def keyboard_stop(self):
        result = self.keyboard_control.stop()
        self.apply_keyboard_result(result)

    def apply_keyboard_result(self, result):
        self.clear_all_key_highlights()

        active_key = result.get("active_key")
        if active_key is not None:
            self.set_key_highlight(active_key, True)

        if "status_text" in result:
            self.lbl_kb_status.configure(text=result["status_text"], text_color=result["status_color"])

        if result.get("action") == "error":
            self.visualization.update_state(self.visualization.visual_axis, False, "Stopped")
        elif result.get("action") == "stop":
            self.lbl_kb_status.configure(text="Current Command: Stopped", text_color="gray")
            self.visualization.update_state(self.visualization.visual_axis, False, "Stopped")

        elif result.get("action") == "command":
            self.visualization.update_state(
                result["axis"],
                result["is_rotating"],
                result["mode_label"],
                result.get("motion_direction"),
            )
            try:
                axis = result["axis"]
                max_amp = self.basic_control.get_max_calibrated_amplitude(
                    "Cartesian",
                    axis[0],
                    axis[1],
                    axis[2],
                    "Sinusoid",
                    {
                        "xP": self.cal_xP.get(),
                        "xM": self.cal_xM.get(),
                        "yP": self.cal_yP.get(),
                        "yM": self.cal_yM.get(),
                        "z": self.cal_z.get(),
                    },
                    self.entry_kb_hz.get(),
                )
                requested_amp = abs(float(self.entry_kb_amp.get()))
                clipped = requested_amp > max_amp + 1e-9
                self.lbl_kb_status.configure(
                    text=f"{result['status_text']} | Max: {max_amp:.2f} mT",
                    text_color="#c62828" if clipped else result["status_color"],
                )
            except (KeyError, TypeError, ValueError):
                pass

    def set_key_highlight(self, key, pressed):
        if key not in self.key_widgets:
            return

        widget = self.key_widgets[key]

        if pressed:
            widget.configure(fg_color="#1a5c28", hover_color="#1a5c28", text_color="white")
        else:
            widget.configure(fg_color="#D9D9D9", hover_color="#C8C8C8", text_color="black")

    def clear_all_key_highlights(self):
        for key in self.key_widgets:
            self.set_key_highlight(key, False)

    # ============================================================
    # DUALSENSE CALLBACKS
    # ============================================================
    def connect_dual_sense(self):
        if self.dualsense.connect():
            self.lbl_ds_connection.configure(text="Controller: Connected", text_color="green")
            print("DualSense controller connected.")
        else:
            state = self.dualsense.get_display_state()
            self.lbl_ds_connection.configure(text="Controller: Connection failed", text_color="red")
            print(f"DualSense connection error: {state['last_error']}")

    def poll_dual_sense(self):
        active = self.tabview.get() == "DualSense"
        self.dualsense.update(active=active)

        if active:
            self.update_dual_sense_display()
            state = self.dualsense.get_display_state()
            self.visualization.update_state(
                axis=(state["x"], state["y"], state["z"]),
                is_rotating=(
                    state["mode"] != "unidirectional"
                    and abs(state["freq"]) > 1e-9
                ),
                mode_label=f"DualSense {state['mode']}",
                motion_direction=state["motion_direction"],
            )

        self.after(50, self.poll_dual_sense)

    def update_dual_sense_display(self):
        state = self.dualsense.get_display_state()

        if state["connected"]:
            self.lbl_ds_connection.configure(text="Controller: Connected", text_color="green")
        else:
            self.lbl_ds_connection.configure(text="Controller: Not connected", text_color="red")

        output_text = "ON" if state["output_on"] else "OFF"
        output_color = "green" if state["output_on"] else "gray"
        self.lbl_ds_output.configure(text=f"Output: {output_text}", text_color=output_color)

        mode_display = {
            "unidirectional": "Unidirectional / Static",
            "sinusoid": "Sinusoidal",
            "square": "Square",
        }.get(state["mode"], state["mode"])
        self.lbl_ds_mode.configure(text=f"Mode: {mode_display}")

        self.lbl_ds_values.configure(
            text=self.dual_sense_values_text(state)
        )

        self.lbl_ds_vector.configure(
            text=(
                f"Vector: X={state['x']:.2f}, Y={state['y']:.2f}, Z={state['z']:.2f} | "
                f"θ={state['theta_deg']:.1f}°"
            )
        )

        rotation_text = "CW / Normal" if state["rotation_sign"] == 1 else "CCW / Opposite"
        self.lbl_ds_rotation.configure(text=f"Rotation: {rotation_text}")

    def dual_sense_values_text(self, state):
        text = (
            f"Amp: {state['amp']:.1f} mT | "
            f"Freq: {state['freq']:.2f} Hz | "
            f"Max Freq: {state['max_freq']:.1f} Hz"
        )
        max_amp = self.dualsense.get_current_max_amplitude()
        return f"{text} | Max: {max_amp:.2f} mT" if max_amp is not None else text

    def dual_sense_stop(self):
        self.dualsense.stop()
        self.update_dual_sense_display()
        self.visualization.update_state(self.visualization.visual_axis, False, "Stopped")

    def reset_dual_sense_values(self):
        self.dualsense.reset()
        self.update_dual_sense_display()
        self.visualization.update_state((1, 0, 0), False, "DualSense Reset")

    # ============================================================
    # ANIMATION / UTILITY / SHUTDOWN
    # ============================================================
    def animate(self):
        self.visualization.draw_once()
        self.after(50, self.animate)

    def set_entry(self, entry, value):
        entry.delete(0, ctk.END)
        entry.insert(0, value)

    def on_close(self):
        try:
            self.dualsense.disconnect()
        except Exception:
            pass

        try:
            self.hardware.safe_stop_disconnect()
        except Exception:
            pass

        self.destroy()


if __name__ == "__main__":
    try:
        app = MagneticControlSystem()
        app.mainloop()
    except KeyboardInterrupt:
        pass
