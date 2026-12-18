"""Simple per-coil current and TMAG field diagnostic GUI.

This intentionally uses the same :class:`MagneticControllerLib` backend as the
main GUI.  It sends only commands already supported by the Teensy firmware:

    drivers on/off
    coil <xp|xm|yp|ym|z> <amps>
    stop

The firmware's ``coil`` command drives one physical coil and returns the other
four to neutral, so this tool is deliberately a one-coil-at-a-time diagnostic.
"""

import math
import time
from tkinter import filedialog

import customtkinter as ctk

from GUI_Helper_Teensy_Lib import MagneticControllerLib


COILS = (
    ("xp", "X+ coil"),
    ("xm", "X- coil"),
    ("yp", "Y+ coil"),
    ("ym", "Y- coil"),
    ("z", "Z coil"),
)
MAX_CURRENT_A = 10.0


class CoilDiagnosticGUI(ctk.CTk):
    """Small hardware diagnostic for direct coil-current tests."""
    controller_class = MagneticControllerLib
    coils = COILS
    current_range_text = "Allowed range: -10.0 A to +10.0 A"

    def __init__(self):
        super().__init__()

        self.title("Coil Current / TMAG Diagnostic")
        self.geometry("920x720")
        self.minsize(820, 650)
        ctk.set_appearance_mode("Light")

        self.mag = self.controller_class()
        self.current_entries = {}
        self.run_buttons = {}
        self.active_channel = None
        self.active_current_a = 0.0

        self.grid_columnconfigure(0, weight=1)
        self.grid_rowconfigure(0, weight=1)
        self._build_ui()
        self.refresh_ports()
        self._set_hardware_controls(False)

        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self.after(10, self.poll_live_field)

    def _build_ui(self):
        page = ctk.CTkFrame(self, fg_color="#F7F7F7", corner_radius=12)
        page.grid(row=0, column=0, padx=18, pady=18, sticky="nsew")
        page.grid_columnconfigure(0, weight=1)
        page.grid_columnconfigure(1, weight=1)
        page.grid_rowconfigure(2, weight=1)

        ctk.CTkLabel(
            page,
            text="Coil Current / TMAG Diagnostic",
            font=("Arial", 26, "bold"),
        ).grid(row=0, column=0, columnspan=2, padx=18, pady=(16, 4))
        ctk.CTkLabel(
            page,
            text=(
                "Direct-current tests using the existing Teensy protocol. "
                "Only the selected physical coil is energized; the other four are neutral."
            ),
            font=("Arial", 13),
            text_color="#555555",
            wraplength=820,
        ).grid(row=1, column=0, columnspan=2, padx=18, pady=(0, 12))

        left = ctk.CTkFrame(page, corner_radius=10, fg_color="#ECECEC")
        left.grid(row=2, column=0, padx=(14, 7), pady=(0, 14), sticky="nsew")
        left.grid_columnconfigure(0, weight=1)

        right = ctk.CTkFrame(page, corner_radius=10, fg_color="#ECECEC")
        right.grid(row=2, column=1, padx=(7, 14), pady=(0, 14), sticky="nsew")
        right.grid_columnconfigure(0, weight=1)

        self._build_connection_card(left)
        self._build_coil_card(left)
        self._build_field_card(right)
        self._build_recording_card(right)

    def _build_connection_card(self, parent):
        ctk.CTkLabel(parent, text="Hardware", font=("Arial", 18, "bold")).grid(
            row=0, column=0, padx=14, pady=(14, 8), sticky="w"
        )

        connection_row = ctk.CTkFrame(parent, fg_color="transparent")
        connection_row.grid(row=1, column=0, padx=14, pady=(0, 7), sticky="ew")
        connection_row.grid_columnconfigure(0, weight=1)

        self.port_option = ctk.CTkOptionMenu(connection_row, values=["No Ports"])
        self.port_option.grid(row=0, column=0, padx=(0, 6), sticky="ew")
        self.btn_refresh = ctk.CTkButton(
            connection_row,
            text="Refresh",
            width=82,
            fg_color="#6c757d",
            hover_color="#5a6268",
            command=self.refresh_ports,
        )
        self.btn_refresh.grid(row=0, column=1)

        self.btn_connect = ctk.CTkButton(
            parent,
            text="Connect",
            fg_color="#555555",
            hover_color="#444444",
            command=self.toggle_connection,
        )
        self.btn_connect.grid(row=2, column=0, padx=14, pady=(0, 5), sticky="ew")
        self.lbl_connection = ctk.CTkLabel(
            parent,
            text="Disconnected",
            text_color="#c62828",
            font=("Arial", 13, "bold"),
            wraplength=370,
        )
        self.lbl_connection.grid(row=3, column=0, padx=14, pady=(0, 8))

        driver_row = ctk.CTkFrame(parent, fg_color="transparent")
        driver_row.grid(row=4, column=0, padx=14, pady=(0, 5), sticky="ew")
        driver_row.grid_columnconfigure((0, 1), weight=1)
        self.btn_drivers_on = ctk.CTkButton(
            driver_row,
            text="Drivers ON",
            fg_color="#218838",
            hover_color="#1a6e2d",
            command=self.drivers_on,
        )
        self.btn_drivers_on.grid(row=0, column=0, padx=(0, 4), sticky="ew")
        self.btn_drivers_off = ctk.CTkButton(
            driver_row,
            text="Drivers OFF",
            fg_color="#dc3545",
            hover_color="#bd2130",
            command=self.drivers_off,
        )
        self.btn_drivers_off.grid(row=0, column=1, padx=(4, 0), sticky="ew")
        self.lbl_drivers = ctk.CTkLabel(
            parent,
            text="Enable signal: unknown · power unmonitored",
            text_color="#c62828",
            font=("Arial", 13, "bold"),
        )
        self.lbl_drivers.grid(row=5, column=0, padx=14, pady=(0, 12))

    def _build_coil_card(self, parent):
        ctk.CTkLabel(parent, text="Direct Coil Current", font=("Arial", 18, "bold")).grid(
            row=6, column=0, padx=14, pady=(5, 3), sticky="w"
        )
        ctk.CTkLabel(
            parent,
            text=self.current_range_text,
            text_color="#555555",
        ).grid(row=7, column=0, padx=14, pady=(0, 8), sticky="w")

        table = ctk.CTkFrame(parent, fg_color="transparent")
        table.grid(row=8, column=0, padx=14, pady=(0, 7), sticky="ew")
        table.grid_columnconfigure(1, weight=1)

        for row, (channel, label) in enumerate(self.coils):
            ctk.CTkLabel(table, text=label, width=72, anchor="w", font=("Arial", 13, "bold")).grid(
                row=row, column=0, padx=(0, 8), pady=4, sticky="w"
            )
            entry = ctk.CTkEntry(table, placeholder_text="Current (A)")
            entry.insert(0, "0.0")
            entry.grid(row=row, column=1, padx=(0, 8), pady=4, sticky="ew")
            entry.bind("<Return>", lambda _event, ch=channel: self.run_coil(ch))
            self.current_entries[channel] = entry

            button = ctk.CTkButton(
                table,
                text="Run",
                width=72,
                command=lambda ch=channel: self.run_coil(ch),
            )
            button.grid(row=row, column=2, pady=4)
            self.run_buttons[channel] = button

        self.btn_zero = ctk.CTkButton(
            parent,
            text="STOP / ZERO ALL COILS",
            height=42,
            fg_color="#dc3545",
            hover_color="#bd2130",
            font=("Arial", 14, "bold"),
            command=self.zero_coils,
        )
        self.btn_zero.grid(row=9, column=0, padx=14, pady=(4, 6), sticky="ew")
        self.lbl_command = ctk.CTkLabel(
            parent,
            text="Command: idle",
            text_color="#555555",
            font=("Arial", 13, "bold"),
            wraplength=390,
        )
        self.lbl_command.grid(row=10, column=0, padx=14, pady=(0, 14))

    def _build_field_card(self, parent):
        ctk.CTkLabel(parent, text="Live TMAG Field", font=("Arial", 18, "bold")).grid(
            row=0, column=0, padx=14, pady=(14, 3), sticky="w"
        )
        ctk.CTkLabel(
            parent,
            text="Mapped into the same coil/system axes as the main GUI",
            text_color="#555555",
        ).grid(row=1, column=0, padx=14, pady=(0, 14), sticky="w")

        self.field_labels = {}
        for row, (key, label, color) in enumerate(
            (
                ("bx_mT", "X", "#b71c1c"),
                ("by_mT", "Y", "#1565c0"),
                ("bz_mT", "Z", "#1b5e20"),
                ("mag_mT", "|B|", "#4a148c"),
            ),
            start=2,
        ):
            field_row = ctk.CTkFrame(parent, fg_color="#FFFFFF", corner_radius=8)
            field_row.grid(row=row, column=0, padx=14, pady=5, sticky="ew")
            field_row.grid_columnconfigure(1, weight=1)
            ctk.CTkLabel(
                field_row, text=label, width=54, font=("Arial", 20, "bold"), text_color=color
            ).grid(row=0, column=0, padx=(12, 4), pady=9)
            value_label = ctk.CTkLabel(
                field_row,
                text="+0.000 mT",
                font=("Consolas", 24, "bold"),
                anchor="e",
            )
            value_label.grid(row=0, column=1, padx=(4, 12), pady=9, sticky="e")
            self.field_labels[key] = value_label

        self.lbl_stream = ctk.CTkLabel(
            parent,
            text="TMAG stream: waiting for connection",
            text_color="#555555",
            font=("Consolas", 12),
        )
        self.lbl_stream.grid(row=6, column=0, padx=14, pady=(10, 3))

        self.lbl_sensor_axes = ctk.CTkLabel(
            parent,
            text="Raw sensor: X=0.000  Y=0.000  Z=0.000 mT",
            text_color="#666666",
            font=("Consolas", 11),
            wraplength=390,
        )
        self.lbl_sensor_axes.grid(row=7, column=0, padx=14, pady=(0, 14))

    def _build_recording_card(self, parent):
        ctk.CTkLabel(parent, text="TMAG Recording", font=("Arial", 18, "bold")).grid(
            row=8, column=0, padx=14, pady=(8, 5), sticky="w"
        )
        button_row = ctk.CTkFrame(parent, fg_color="transparent")
        button_row.grid(row=9, column=0, padx=14, pady=(0, 6), sticky="ew")
        button_row.grid_columnconfigure((0, 1), weight=1)
        self.btn_start_log = ctk.CTkButton(
            button_row,
            text="Start CSV",
            fg_color="#1a5c28",
            hover_color="#144a20",
            command=self.start_field_log,
        )
        self.btn_start_log.grid(row=0, column=0, padx=(0, 4), sticky="ew")
        self.btn_stop_log = ctk.CTkButton(
            button_row,
            text="Stop CSV",
            fg_color="#6c757d",
            hover_color="#5a6268",
            command=self.stop_field_log,
        )
        self.btn_stop_log.grid(row=0, column=1, padx=(4, 0), sticky="ew")
        self.lbl_log = ctk.CTkLabel(
            parent,
            text="CSV: not logging",
            text_color="#555555",
            wraplength=390,
        )
        self.lbl_log.grid(row=10, column=0, padx=14, pady=(0, 14))

    def refresh_ports(self):
        ports = self.mag.get_ports()
        self.port_option.configure(values=ports)
        current = self.port_option.get()
        if current not in ports:
            self.port_option.set(ports[0])

    def toggle_connection(self):
        if self.mag.is_connected():
            self.mag.disconnect()
            self.active_channel = None
            self.active_current_a = 0.0
            self.btn_connect.configure(text="Connect", fg_color="#555555")
            self.lbl_connection.configure(text="Disconnected", text_color="#c62828")
            self.lbl_drivers.configure(text="Enable signal: unknown · power unmonitored", text_color="#555555")
            self.lbl_command.configure(text="Command: idle", text_color="#555555")
            self.lbl_log.configure(text="CSV: not logging", text_color="#555555")
            self._set_hardware_controls(False)
            return

        port = self.port_option.get()
        if port == "No Ports":
            self.lbl_connection.configure(text="No valid port selected", text_color="#c62828")
            return

        self.lbl_connection.configure(text=f"Connecting to {port}…", text_color="#b26a00")
        self.update_idletasks()
        if self.mag.connect(port):
            self.btn_connect.configure(text="Disconnect", fg_color="#dc3545")
            self.lbl_connection.configure(text=f"Connected: {port}", text_color="#1b6e36")
            self.lbl_drivers.configure(text="Enable signal: OFF · power unmonitored", text_color="#555555")
            self._set_hardware_controls(True)
        else:
            detail = self.mag.connection_error or "No connection details available."
            self.lbl_connection.configure(text=f"{port}: {detail}", text_color="#c62828")
            self._set_hardware_controls(False)

    def _set_hardware_controls(self, connected):
        state = "normal" if connected else "disabled"
        self.btn_drivers_on.configure(state=state)
        self.btn_drivers_off.configure(state=state)
        self.btn_zero.configure(state=state)
        self.btn_start_log.configure(state=state)
        self.btn_stop_log.configure(state=state)
        for button in self.run_buttons.values():
            button.configure(state=state)

    def drivers_on(self):
        try:
            enabled = self.mag.drivers_on()
            if not enabled:
                raise RuntimeError("Teensy did not acknowledge enable ON.")
            self.lbl_drivers.configure(text="Enable signal: ON · power unmonitored", text_color="#555555")
            if self.active_channel is not None:
                self._show_active_command()
        except Exception as exc:
            self.lbl_drivers.configure(text=f"Drivers ON failed: {exc}", text_color="#c62828")

    def drivers_off(self):
        try:
            enabled = self.mag.drivers_off()
            if enabled:
                raise RuntimeError("Teensy did not acknowledge enable OFF.")
            self.lbl_drivers.configure(text="Enable signal: OFF · power unmonitored", text_color="#555555")
            if self.active_channel is not None:
                self._show_active_command()
        except Exception as exc:
            self.lbl_drivers.configure(text=f"Drivers OFF failed: {exc}", text_color="#c62828")

    @staticmethod
    def parse_current(value):
        """Validate a direct-current entry using the firmware/backend limit."""
        try:
            amps = float(value)
        except (TypeError, ValueError) as exc:
            raise ValueError("Current must be a number.") from exc
        if not math.isfinite(amps):
            raise ValueError("Current must be finite.")
        if abs(amps) > MAX_CURRENT_A:
            raise ValueError(f"Current must be between -{MAX_CURRENT_A:g} A and +{MAX_CURRENT_A:g} A.")
        return amps

    def run_coil(self, channel):
        if not self.mag.is_connected():
            self.lbl_command.configure(text="Connect to the Teensy first.", text_color="#c62828")
            return False
        try:
            amps = self.parse_current(self.current_entries[channel].get())
            self.mag.single_coil_amps(channel, amps)
        except Exception as exc:
            self.lbl_command.configure(text=f"Command rejected: {exc}", text_color="#c62828")
            return False

        self.active_channel = channel
        self.active_current_a = amps
        self._show_active_command()
        return True

    def _show_active_command(self):
        label = dict(self.coils).get(self.active_channel, str(self.active_channel))
        if self.mag.are_drivers_enabled():
            text = f"Active: {label} at {self.active_current_a:+.4f} A"
            color = "#1b6e36"
        else:
            text = (
                f"Prepared: {label} at {self.active_current_a:+.4f} A; "
                "drivers are OFF"
            )
            color = "#b26a00"
        self.lbl_command.configure(text=text, text_color=color)

    def zero_coils(self):
        if not self.mag.is_connected():
            self.lbl_command.configure(text="Connect to the Teensy first.", text_color="#c62828")
            return
        try:
            self.mag.stop()
            self.active_channel = None
            self.active_current_a = 0.0
            self.lbl_command.configure(text="Command: all coils zeroed", text_color="#555555")
        except Exception as exc:
            self.lbl_command.configure(text=f"Stop failed: {exc}", text_color="#c62828")

    def poll_live_field(self):
        try:
            field = self.mag.get_latest_coil_field()
            for key, label in self.field_labels.items():
                label.configure(text=f"{field.get(key, 0.0):+9.3f} mT")

            rate = field.get("sample_rate_hz", 0.0)
            bad = field.get("bad_packets", 0)
            if self.mag.is_connected() and field.get("timestamp_us", 0):
                self.lbl_stream.configure(
                    text=f"TMAG stream: {rate:5.0f} Hz | bad packets: {bad}",
                    text_color="#1b6e36" if rate > 0 else "#b26a00",
                )
            elif self.mag.is_connected():
                self.lbl_stream.configure(text="TMAG stream: waiting for samples…", text_color="#b26a00")
            else:
                self.lbl_stream.configure(text="TMAG stream: disconnected", text_color="#555555")

            self.lbl_sensor_axes.configure(
                text=(
                    f"Raw sensor: X={field.get('sensor_x_mT', 0.0):+.3f}  "
                    f"Y={field.get('sensor_y_mT', 0.0):+.3f}  "
                    f"Z={field.get('sensor_z_mT', 0.0):+.3f} mT"
                )
            )

            if self.mag.is_logging():
                self.lbl_log.configure(
                    text=f"CSV: logging → {self.mag.get_log_path()}", text_color="#1b6e36"
                )
        except Exception as exc:
            self.lbl_stream.configure(text=f"TMAG read error: {exc}", text_color="#c62828")

        self.after(10, self.poll_live_field)

    def start_field_log(self):
        default_name = f"coil_diagnostic_tmag_{time.strftime('%Y%m%d_%H%M%S')}.csv"
        path = filedialog.asksaveasfilename(
            title="Save diagnostic TMAG CSV",
            defaultextension=".csv",
            initialfile=default_name,
            filetypes=[("CSV files", "*.csv"), ("All files", "*.*")],
        )
        if not path:
            return
        try:
            saved_path = self.mag.start_csv_log(path)
            self.lbl_log.configure(text=f"CSV: logging → {saved_path}", text_color="#1b6e36")
        except Exception as exc:
            self.lbl_log.configure(text=f"CSV start failed: {exc}", text_color="#c62828")

    def stop_field_log(self):
        try:
            path = self.mag.stop_csv_log()
            if path:
                self.lbl_log.configure(text=f"CSV saved: {path}", text_color="#555555")
            else:
                self.lbl_log.configure(text="CSV: not logging", text_color="#555555")
        except Exception as exc:
            self.lbl_log.configure(text=f"CSV stop failed: {exc}", text_color="#c62828")

    def on_close(self):
        try:
            if self.mag.is_connected():
                self.mag.stop()
                self.mag.disconnect()
        except Exception:
            pass
        self.destroy()


if __name__ == "__main__":
    try:
        app = CoilDiagnosticGUI()
        app.mainloop()
    except KeyboardInterrupt:
        pass

