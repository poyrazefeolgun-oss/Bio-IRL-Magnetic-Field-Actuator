# Command Reference

This file collects the copy-paste commands used most often with the actuator GUI, calibration runs, and analysis scripts.

Calibration commands write generated data under `calibration_tools\calibration_runs\`. Those output folders are useful locally, but they are intentionally not tracked in GitHub.

## Python GUI

```powershell
python -m pip install -r requirements.txt
python helmholtz_gui.py
```

## Windows EXE

```powershell
.\dist\github\MagneticControlHelmholtz.exe
```

## Calibration Runs

Replace `COM8` with the Teensy port shown in Device Manager or the GUI.

Smoke test:

```powershell
python calibration_tools\calibration_sequence.py --port COM8 --profile smoke
```

Individual physical-coil static calibration:

```powershell
python calibration_tools\calibration_sequence.py --port COM8 --profile coil-static
python calibration_tools\analyze_calibration.py calibration_tools\calibration_runs\<run_folder>
```

Gentler individual-coil pass:

```powershell
python calibration_tools\calibration_sequence.py --port COM8 --profile coil-static --coil-currents 1,2,3,4,5 --coil-cooldown-s 2
```

Full wideband dynamic characterization:

```powershell
python calibration_tools\calibration_sequence.py --port COM8 --profile wideband
python calibration_tools\analyze_calibration.py calibration_tools\calibration_runs\<run_folder>
```

Focused bandwidth run:

```powershell
python calibration_tools\calibration_sequence.py --port COM8 --profile bandwidth
python calibration_tools\analyze_calibration.py calibration_tools\calibration_runs\<run_folder>
```

Sinusoid-only bandwidth run:

```powershell
python calibration_tools\calibration_sequence.py --port COM8 --profile bandwidth --waveforms sinusoid
python calibration_tools\analyze_calibration.py calibration_tools\calibration_runs\<run_folder>
```

## Dynamic Calibration Profile

The GUI-importable profile is written by analysis here:

```text
calibration_tools\calibration_runs\<run_folder>\analysis\dynamic_calibration_profile.csv
```

Validate a profile with a corrected wideband sweep:

```powershell
python calibration_tools\calibration_sequence.py --port COM8 --profile wideband --dynamic-profile calibration_tools\calibration_runs\<source_run>\analysis\dynamic_calibration_profile.csv
python calibration_tools\analyze_calibration.py calibration_tools\calibration_runs\<validation_run>
```

Second-stage corrected refinement sweep:

```powershell
python calibration_tools\calibration_sequence.py --port COM8 --profile refine --dynamic-profile calibration_tools\calibration_runs\<source_run>\analysis\dynamic_calibration_profile.csv --dynamic-settle-s 0.3 --dynamic-record-s 1.0 --dynamic-cooldown-s 0.35
python calibration_tools\analyze_calibration.py calibration_tools\calibration_runs\<refinement_run>
```

Quick diagonal-axis refinement check:

```powershell
python calibration_tools\calibration_sequence.py --port COM8 --profile refine --refine-axes XY45 --dynamic-profile calibration_tools\calibration_runs\<source_run>\analysis\dynamic_calibration_profile.csv --dynamic-settle-s 0.3 --dynamic-record-s 1.0 --dynamic-cooldown-s 0.35
```

Broader arbitrary-axis validation:

```powershell
python calibration_tools\calibration_sequence.py --port COM8 --profile refine --refine-axes X,Y,Z,XY45,XZ45,YZ45,XYZ --dynamic-profile calibration_tools\calibration_runs\<source_run>\analysis\dynamic_calibration_profile.csv
```

## MATLAB

Analyze a calibration run:

```matlab
addpath("calibration_tools")
analyze_calibration_matlab("calibration_tools/calibration_runs/calibration_YYYYMMDD_HHMMSS")
```

Plot individual-coil calibration:

```matlab
addpath("calibration_tools")
plot_individual_coil_calibration("calibration_tools/calibration_runs/calibration_20260525_133839")
```

Plot wideband response:

```matlab
addpath("calibration_tools")
plot_wideband_response("calibration_tools/calibration_runs/calibration_YYYYMMDD_HHMMSS")
```

Unattended wideband export:

```matlab
addpath("calibration_tools")
plot_wideband_response("calibration_tools/calibration_runs/calibration_YYYYMMDD_HHMMSS", false)
```

Analyze GUI CSV recordings interactively:

```matlab
addpath("calibration_tools")
analyze_gui_rotating_field_phase_aligned
```

Analyze GUI CSV recordings from a script:

```matlab
addpath("calibration_tools")
files = "path/to/gui_recording.csv";
settings = table(8, 400, 1, 0, 1, ...
    'VariableNames', {'amplitude_mT','frequency_Hz','axis_x','axis_y','axis_z'});
analyze_gui_rotating_field_phase_aligned(files, settings)
```

Fast processed CSV and summary output:

```matlab
addpath("calibration_tools")
analyze_gui_rotating_field_phase_aligned(files, settings, "output_folder", false)
```

## Release builds

From the project root with GUI dependencies installed, run the following in PowerShell.

```powershell
python -m unittest discover -v
python -m pip wheel . --no-deps -w dist/github
python -m PyInstaller --noconfirm --distpath dist/github --workpath build/github MagneticControlHelmholtz.spec
```

Keep source files, examples, tests and the three calibration assets in the repository. Attach the wheel and Windows executable to a GitHub Release. Exclude local recordings, build caches and experiment folders.
