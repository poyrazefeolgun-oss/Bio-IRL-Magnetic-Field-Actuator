# Bio-IRL Magnetic Field Actuator

Control static, rotating and oscillating magnetic fields with a Teensy. Record TMAG readings in both sensor and coil coordinates. The Windows app and Python library share three calibrated setups.

**[Download Windows EXE](https://github.com/poyrazefeolgun-oss/Bio-IRL-Magnetic-Field-Actuator/releases/latest/download/MagneticControlHelmholtz.exe)** · **[Download Python wheel](https://github.com/poyrazefeolgun-oss/Bio-IRL-Magnetic-Field-Actuator/releases/latest/download/magnetic_actuation-1.0.0-py3-none-any.whl)** · **[Latest release](https://github.com/poyrazefeolgun-oss/Bio-IRL-Magnetic-Field-Actuator/releases/latest)**

| Start here | What you need |
| --- | --- |
| **Windows app** | Run the EXE directly. Python is optional. Choose Microscope Mount, Helmholtz or Helmholtz Custom while disconnected. |
| **Python experiments** | Python 3.10+ and the [API guide](docs/PYTHON_API.md). The installer pulls in pyserial. |
| **Source and development** | [Build commands](docs/COMMANDS.md) · [GUI entry point](helmholtz_gui.py) · [Teensy firmware](Teensy_Code2/Teensy_Code2.ino) · [Calibration tools](calibration_tools/) |

> Check the [driver wiring and limits](docs/PYTHON_API.md#sessions-and-calibration) before enabling output. Use one program per serial port. Current commands are estimates. The TMAG measures field, not driver current.

## Python quick start

Install the release directly or run `python -m pip install .` from a checkout.

```shell
python -m pip install https://github.com/poyrazefeolgun-oss/Bio-IRL-Magnetic-Field-Actuator/releases/latest/download/magnetic_actuation-1.0.0-py3-none-any.whl
```

Inspect the calibrated limits without opening a port or energizing a coil.

```python
from magnetic_control import Controller, list_ports

print(list_ports())
for mode in ("microscope", "helmholtz", "custom"):
    print(mode, Controller(None, mode).axis_limits())
```

### Library and examples

| Task | Python methods | Working example |
| --- | --- | --- |
| Select a setup and inspect limits | `Controller`, `list_ports`, `axis_limits` | [Inspect presets](examples/inspect_presets.py) |
| Measure and log magnetic fields | `read_field`, `history`, `start_csv`, `stop_csv` | [TMAG recorder](examples/read_tmag.py) |
| Apply a timed field | `static_field`, `rotate`, `oscillate` | [Field experiment](examples/apply_field.py) |
| Control drivers | `enable`, `driver_current`, `stop`, `disable` | [Command reference](docs/PYTHON_API.md#actuation) |

The [Python library](magnetic_control.py) wraps the [controller backend](helmholtz_backend.py), [coil model](helmholtz_profile.py) and [serial interface](GUI_Helper_Teensy_Lib.py). See [bundled calibration files](assets/) for the measured profiles.

## Windows app guide


**Live TMAG** pauses or resumes sample processing on the PC. Pausing clears the live readings and plots and closes CSV logging. The Teensy keeps sampling and streaming. Resume live readings before calibration. Keep the existing firmware.
This release uses the existing Teensy serial commands.

## Three global modes

Use the toggle above the same five tabs: Basic, Calibration, Keyboard, DualSense, Magnetic Field Measurements. Switch while disconnected. Each mode retains separate settings during the session and output remains OFF after switching.

- **Microscope Mount** retains the original output mapping, calibration factors, dynamic CSV correction, keyboard controls and DualSense tuning. Static / rotating commands use the original firmware functions and timing.
- **Helmholtz (0–50 Hz)** uses the parallel X-pair wiring, a separate measured calibration profile and current limits. Its Basic view emphasizes static fields; the same keyboard and DualSense controls support rotation with fine frequency adjustment. The Calibration tab contains the automatic sequence and individual pulse tools.
- **Helmholtz Custom (0–50 Hz)** offers the same field, keyboard, DualSense, measurement and calibration controls with user-assigned driver wiring. Both Helmholtz modes keep their own calibration and settings. Reconnect with the mode that matches the physical wiring.

## Helmholtz Custom wiring

In **Calibration → Custom driver mapping**, assign one load to each of MD1–MD5, then click **Apply mapping** while disconnected. The bundled X-biased preset uses MD1 Z pair, MD2 +Y, MD3 -Y, MD4 +X and MD5 -X. A different saved mapping takes precedence and requires a matching profile. Choose any one axis as the shared pair and assign its two coils to one driver as a pair. Assign the other four coils individually. The app saves your choices locally.

Independently driven coils each supply half of their axis demand. The shared driver's slope is the net field per total driver amp. Changing wiring clears the active calibration and direction-test results. Run calibration for the new mapping. Custom profiles include the five driver assignments and load only when those assignments match. Older X Biased profiles are associated with the wiring used at the time they were created.

Both Helmholtz modes allow up to 10 A total per driver under **Calibration → Show manual slopes and current limits**. The December 17 presets use 10/8/8/8/8 A for standard Helmholtz and 10 A per driver for X-biased. Applied profiles retain their tested limits. Microscope Mount already uses the existing ±10 A Teensy output range.

Both Helmholtz modes accept up to 50 Hz in Basic, Keyboard and DualSense. The automatic rotation checks still cover 0.1–5 Hz. At 50 Hz the PC stream targets roughly four command updates per cycle, and actual field quality depends on the hardware and timing.

## Standard Helmholtz wiring

| Driver | Load | Original channel name | DAC output | Enable pin | Maximum total driver command |
|---|---|---|---|---|---|
| MD1 | Both X coils in parallel | xp | 0x60 A | 2 | 10 A |
| MD2 | +Y | xm | 0x60 B | 3 | 10 A |
| MD3 | -Y | yp | 0x60 C | 4 | 10 A |
| MD4 | +Z | ym | 0x60 D | 5 | 10 A |
| MD5 | -Z | z | 0x61 A | 6 | 10 A |

The old analog scaling is retained: 0 V = -10 A, 2.5 V = 0 A, 5 V = +10 A. Software current is commanded driver current, not measured current. Identical parallel X coils should split MD1 current approximately equally (10 A total is about 5 A each); this software cannot measure that split. Driver limits can be lowered. ESCON settings and coil thermal limits must match the actual hardware.

The **Motor drivers** status shows the Teensy's acknowledgement of the ON/OFF signal sent to its enable outputs.

## Automatic calibration, using the existing firmware

1. Select Helmholtz and connect to the existing Teensy. Verify live TMAG readings.
2. Secure the TMAG at the working center of the coils. Keep its orientation fixed. Step 1 can test the driver-to-sensor alignment and select the source sensor axis plus sign for each system axis. The default is sensor Y -> system X, sensor Z -> system Y, sensor X -> system Z, with signs +1, -1, -1.
3. Open Calibration. Set the sweep peak (default **1 A total per driver**). Each row's current limit also caps the sweep. Static checks (about 2 minutes) are selected by default; the full sequence (about 7 minutes) also validates rotations.
4. Click **Calibrate all five drivers** (or the fixed footer **Calibrate all five** button) and choose a parent output folder. The sequence enables drivers automatically during trials. Other field commands and profile edits are blocked while it runs. STOP or Drivers OFF aborts it.
5. A passing run saves and applies `profile.json` and leaves outputs zero / drivers OFF. Failed or cancelled runs retain partial records and restore the previous profile. Later use **Load + apply profile** to restore it in one action, with outputs OFF.

The full run has 106 scenarios: initial baseline; 60 individual driver scenarios (zero, +/-20/40/60/80/100% of each sweep peak, zero again); a validation baseline; 14 static axis / diagonal checks; and 30 rotations (XY, XZ, YZ at +/-0.1, +/-0.5, +/-1, +/-2, +/-5 Hz, at least 3 cycles each).

The software regresses all three field components against each driver's signed commanded current. It compares the enabled 0 A readings with the disabled validation baseline, then uses the resulting field offset and cross-axis responses when calculating currents. Negative slopes can represent reversed coil polarity. The driver fit still requires R2 >= .98, peak residual <= 10%, and off-axis slope <= 25% of the intended-axis slope. Static vector validation still allows 10% error. Rotation fits check gain, ellipticity, plane leakage, distortion and direction (15% thresholds).

The applied profile is capped to the current range actually swept, including the current needed to compensate the enabled-zero offset. To cover a larger range later, increase both the sweep peak and the row limits as appropriate, within the existing caps. MD1's calibration represents the net field from both X coils per total driver amp. The corrected profile keeps the nominal sharing of the Y and Z coil pairs. Existing slope-only profiles remain loadable. Run automatic calibration to generate a corrected profile.

Run folders contain `samples.csv`, `scenarios.csv`, `driver_fits.csv`, `report.json`, and, after a successful fit, `candidate_profile.json`. Only a full validation pass produces `profile.json`. This fits static factors and checks rotating fields; it does not create a frequency-dependent compensation profile or certify field amplitudes beyond those tested. Square-wave validation is not included.

The individual +/- pulse buttons remain for quick two-point checks. Their timing, the automatic sequence timing, and the companion diagnostic's optional five-second pulse timer are controlled by the PC. Normal completion / cancellation sends stop and drivers off. **No new firmware watchdog is assumed: a PC/application failure does not guarantee that the existing firmware will autonomously zero its last command.**

## How the new mapping works without modifying firmware

The existing `coil` command is retained for individual-driver tests. For combined Helmholtz fields the PC translates desired field components into five signed driver currents and sends only existing `cal` and `f1` commands.

The original firmware writes currents `[bx*c0, -bx*c1, by*c2, -by*c3, bz*c4]`. Sending `f1 1 1 1 sqrt(3)` produces unit internal components. Signed factors `[I0, -I1, I2, -I3, I4]` therefore set all five desired physical currents simultaneously. These transport factors are computed internally; the user's measured Helmholtz calibration stays in the PC profile. Original mode restores its own calibration on connection.

Helmholtz rotations are streamed by a PC worker targeting about 200 updates/second, with phase derived from a monotonic clock. Windows/USB scheduling introduces timing jitter, so this is not equivalent to a hard real-time oscillator. The automatic rotation scenarios measure the resulting field quality. Microscope Mount mode continues to use the original firmware-timed oscillator, unchanged.

## Diagnostic and development

`dist/standalone-diagnostic-pulse/HelmholtzCoilDiagnosticGUI.exe` is the current standalone diagnostic. Disconnect the main app before connecting the diagnostic to the same COM port. The diagnostic reports serial and Teensy initialization errors in the connection panel. Current entries use total driver amperage. **5 s pulse** is on by default. The timer starts when Run applies current with enable ON, or when enable turns ON for a prepared command. The app sends stop and requests enable OFF after five seconds. Switch **5 s pulse** off for continuous output. Changing modes clears any current command and requests enable OFF.

Sources: `helmholtz_gui.py`, `helmholtz_backend.py`, `helmholtz_profile.py`, `helmholtz_sequence.py`. Original GUI, libraries, dynamic assets and legacy calibration helpers are retained. Do not use old physical coil schedules on the new wiring.

```powershell
python -m unittest discover -v
python -m PyInstaller --noconfirm --distpath dist/github --workpath build/original-firmware MagneticControlHelmholtz.spec
python -m PyInstaller --noconfirm --distpath dist/standalone-diagnostic-pulse --workpath build/standalone-diagnostic CoilDiagnosticGUI.spec
```

Software checks include full simulated calibration, the original firmware's five-output equations, arbitrary-axis PC waveform samples, cancellation, stream loss and validation rollback. Runtime libraries remain the original CustomTkinter, serial and DualSense/HID dependencies.

## Interface refresh

The latest UI starts maximized and also supports resized windows down to 1000 x 620. The same five tabs are available in each mode. Basic, keyboard and controller pages use compact cards and scroll when required. The sidebar has smaller visualization / live-field tiles, grouped connection controls, and persistent Stop field / Drivers OFF buttons. Helmholtz calibration profile actions stay in a fixed footer while the sequence and coil settings scroll. Original calibration tools and plots use the same visual style. Live graphs use a light background with legible pixel-sized labels.

The sidebar shows the active field command below the sphere and the live TMAG magnitude when telemetry is available. The blue vector follows the commanded waveform and direction at its requested rate, through 50 Hz. For higher frequencies the display slows the command preview to 50 Hz and hides the measured vector to avoid a misleading aliased motion. Live TMAG numbers remain available. The **Record TMAG to CSV** switch starts off. Turning it on opens a save dialog. Turning it off closes the log while live TMAG readings continue. The motor-driver card shows the acknowledged ON/OFF state, a disconnected state, or an error with its details. `responsive_ui.py` contains the presentation mixin. The interface uses the existing Teensy firmware.

Checks: the existing 32 software tests pass, plus layout checks across both modes and all five tabs at 1000 x 620, 1280 x 720, and 1440 x 820. The packaged EXE also passes the offline mode / tab check. No hardware was connected during UI review.

## Gradual DualSense driving (Helmholtz only)

The latest EXE adds gradual driving controls in Helmholtz > DualSense. Microscope Mount mode delegates input handling to the previous controller implementation; its mappings and firmware-timed operation remain unchanged. No Teensy firmware update is required.

| Control | Helmholtz action |
|---|---|
| X | Field output ON/OFF; enabling ramps field strength up, disabling stops immediately |
| Circle | Immediate field stop and Drivers OFF; re-enable drivers in the sidebar afterward |
| Triangle | Switch static / driving when rotation frequency is zero; output turns OFF and must be enabled with X |
| R2 | Driving: gradual forward acceleration. Static: increase field-strength target |
| L2 | Driving: brake first, then release and press again to reverse. Static: decrease field-strength target |
| Left stick left/right | Rate-based steering; center holds the current heading. Vertical input is not throttle |
| Right stick up/down | Gradual elevation adjustment; right-stick horizontal movement is unused |
| R3 | Gradually return elevation to level |
| L1 / R1 | Lower / raise the maximum frequency in 0.1 Hz steps, with gradual hold repeat, capped at 50 Hz |
| D-pad up/down | Field-strength target in 0.1 mT steps, with gradual hold repeat |
| Hold L3 | Precision control: steering, acceleration and field-strength adjustment run at 30% of their normal rates |
| Square | Driving: controlled braking to zero frequency. Static: ramp field strength to zero |

Driving uses sinusoidal rotation. Square no longer selects a square waveform in Helmholtz controller mode. D-pad left/right no longer flips rotation instantaneously; reverse is controlled by the pedals. The Basic tab still provides its existing waveform options.

The defaults are a radial 15% activation deadzone with 10% release hysteresis, curved low-input sensitivity, 0.18 s stick smoothing, steering capped at 80 degrees/second at rest (reduced at higher frequencies), elevation capped at 30 degrees/second, 5 s zero-to-maximum acceleration, 1.5 s maximum-to-zero braking, and 3 s coasting. Releasing a centered stick immediately holds the resulting angle. Ordinary field-strength output changes are limited to 1 mT/second, or 0.3 mT/second in precision mode; current-limit reductions and immediate stop controls take priority.

Adjust these values in the **Driving feel / Helmholtz** card further down the DualSense page. Turn controller output OFF before applying new settings. Settings persist for the current application session and are independent of the original system's controller settings.

The display distinguishes actual commanded field strength from its target and shows heading and precision state. Frequency is a command to the magnetic field, not a measurement of robot speed. A static field can remain on while you inspect another tab; driving output pauses when leaving the controller tab. Circle is recognized from other tabs while the controller is connected. A reported HID disconnect or stopped input thread commands a field stop and Drivers OFF; unsuccessful driver-disable acknowledgment is reported in the controller status.

The PC waveform generator preserves rotation phase when frequency or amplitude changes and transports the rotation-plane basis smoothly as steering changes, preventing repeated phase resets or basis flips during gradual driving. It still uses the existing Teensy serial commands.

Tests include center drift, hysteresis, gentle boundary activation, steering-rate limits, held-heading behavior, slow elevation reset, acceleration/braking/coasting timing, release-before-reverse, precision scaling, output ramping, immediate stops, reported controller loss, session settings and original-mode delegation. Controller and coil behavior still needs a physical check on the actual setup; no hardware was energized during development.

## Keyboard entry focus fix

Physical WASDZX controls work with Windows Num Lock enabled. Num Lock is no longer mistaken for Alt; Ctrl/Alt shortcuts remain excluded. With a direction active, Enter immediately applies the edited Hz and mT values to that same direction without stopping or toggling it. While stopped, Enter only commits values. This was verified with native Windows keyboard input and hardware transport disabled: W at 10 Hz followed by Enter at 15 Hz emitted the updated command without an intervening stop. Native Z and X were also verified.

The latest release fixes movement keys being inserted into the Hz / mT boxes. Both global modes recognize the focused inner Tk editor, so WASDZX and T/Y/O/P do not send movement or adjustment commands while typing. Keyboard numeric boxes reject stray letters. Press Enter or click outside after editing to commit the values and return focus to keyboard control; switching tabs also releases hidden editor focus. Escape restores the previous valid values. Space still stops movement while a keyboard value box is focused.

Invalid values no longer cause the keyboard command manager or value-adjustment shortcuts to fall back to 10 Hz / 5 mT. GUI editing restores the last valid value with an explanation; malformed direct movement commands are stopped without sending a replacement field command. Held movement keys issue a single toggle until released, rather than repeatedly toggling due to key repeat.

Focus regression tests reproduce editing 15 Hz / 2.75 mT, clicking the background, and pressing W; the emitted command retains the entered values. Tests also cover inner editor detection, blocked letters / hotkeys during editing, Enter, Space, invalid values, repeat handling, mode-specific values, and switching from a different tab's text editor. These changes are entirely in the PC application; firmware is unchanged.

## Single-axis waveforms and guided calibration

Use the latest `dist/github/MagneticControlHelmholtz.exe`. No firmware upload is needed.

### Sine or square wave along X, Y or Z

In Helmholtz > Basic, select **Axis sine** or **Axis square**, choose X, Y or Z under **Field axis**, and enter a positive peak field in mT and frequency from **0.01 to 50 Hz**. Apply a measured profile and turn Drivers ON, then click **Apply field**. The sine varies continuously through zero, while the square switches between positive and negative peak at 50% duty. Both transverse commanded fields remain zero. Each mode uses the driver assignments shown in its wiring table. Amplitude must fit that axis's measured current limits. Stop field, Drivers OFF and disconnect terminate the waveform. **Sinusoid** and **Square** produce rotating fields.

This is a PC-timed waveform using the existing serial protocol. Timing and settling need checking on real hardware; static calibration does not establish square-wave bandwidth.

### Step 1: Check sensor axes and coil polarity

In Helmholtz mode, click **Coil diagnostics** in the main window to open this step. It uses the main app’s Teensy connection. The results list shows which drivers still need testing and the signed raw and mapped direction for each clear result.

Secure the TMAG at the working center and keep its orientation fixed. Choose **MD1 X pair (parallel)**, either independent Y / Z driver, or a calibrated Y / Z pair. Individual driver checks need no profile. For MD1, enter 0.05–5 A per X coil and the diagnostic commands twice that through MD1. For Y and Z enter 0.05–5 driver A. The configured and applied-profile limits cap the total current through each driver. Choose the expected field direction for positive current using your physical coil-frame arrows and click **Test selected coil / pair**. The app samples field OFF, +current and -current, then neutralizes outputs and disables drivers. Other field commands and profile edits are blocked while testing. Calibration sweeps and manual slope quick checks continue to use total driver amps.

Results show signed raw sensor changes for both polarities, the mapped system response and a direction / polarity comparison. Weak responses below 0.01 mT, cross-axis response above 25%, or non-reversing response above 30% are marked unclear. Check centering and wiring before repeating. The MD1 result lists both estimated per-coil amperage and commanded total driver amperage. A calibrated Y / Z pair scales both drivers together so its larger current equals the requested amps.

After clear tests covering system X, Y and Z, **Use detected sensor axes** sets the three raw source axes if the results agree and are distinct. Set each sign against the physical +axis reference. Magnetic readings alone cannot tell a reversed sensor sign from reversed coil wiring. Negative measured slopes can compensate coil polarity in software; physical lead swaps require a new check and calibration. Changing mapping clears the profile and manual slopes.

### Step 2: Calibrate and use

Keep the same sensor position. Leave **Static calibration + checks** selected, choose sweep peak (default 1 total driver A), click **Calibrate all five**, and choose a results folder. The app measures all drivers, validates combined fields, saves and applies a passing profile, and finishes with drivers OFF. Review failures in the displayed status and saved report. The **Full** option adds rotating-field validation. Manual slope, current-limit and individual two-point tools are under **Show manual slopes and current limits**.

The fixed footer keeps calibration, save, load/apply and STOP accessible while scrolling. New JSON profiles use version 2 and include the sensor-axis permutation as well as signs; older version 1 profiles still load with their original fixed mapping. Older EXEs reject version 2 profiles instead of silently ignoring their sensor mapping.

Software validation uses simulated telemetry and offline GUI checks. No physical coils were energized during development.
