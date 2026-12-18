# Magnetic Actuator Calibration Tools

## Recommended Workflow

1. Flash the latest `Teensy_Code2.ino`.
2. Close the GUI so the calibration runner can own the Teensy COM port.
3. Run a short smoke test first:

```powershell
python calibration_tools\calibration_sequence.py --port COM8 --profile smoke
```

For a true physical-coil static calibration before dynamic testing:

```powershell
python calibration_tools\calibration_sequence.py --port COM8 --profile coil-static
python calibration_tools\analyze_calibration.py calibration_tools\calibration_runs\<run_folder>
```

`coil-static` drives only one coil at a time, testing `xP`, `xM`, `yP`, `yM`, and `z`. By default it measures each physical coil at every integer current from `-10 A` through `+10 A`, excluding zero, with a 1 s zero-current cooldown after each recorded point. It requires firmware with the `coil <channel> <amps>` command.

This is a high-current test. Watch coil and driver temperatures and stop the run if a driver faults or heating becomes concerning. For a gentler first pass or a longer recovery time:

```powershell
python calibration_tools\calibration_sequence.py --port COM8 --profile coil-static --coil-currents 1,2,3,4,5 --coil-cooldown-s 2
```

4. Analyze a run:

```powershell
python calibration_tools\analyze_calibration.py calibration_tools\calibration_runs\<run_folder>
```

5. If the smoke run looks sane, run a full characterization:

```powershell
python calibration_tools\calibration_sequence.py --port COM8 --profile full
python calibration_tools\analyze_calibration.py calibration_tools\calibration_runs\<run_folder>
```

For a focused high-frequency rolloff test around the Z-axis knee:

```powershell
python calibration_tools\calibration_sequence.py --port COM8 --profile bandwidth
python calibration_tools\analyze_calibration.py calibration_tools\calibration_runs\<run_folder>
```

To test only sinusoidal fields during the dense sweep:

```powershell
python calibration_tools\calibration_sequence.py --port COM8 --profile bandwidth --waveforms sinusoid
```

For the calibrated sinusoidal rotating-field bandwidth characterization:

```powershell
python calibration_tools\calibration_sequence.py --port COM8 --profile wideband
python calibration_tools\analyze_calibration.py calibration_tools\calibration_runs\<run_folder>
```

`wideband` measures sinusoidal rotating fields about X, Y, and Z at `2`, `4`,
`6`, and `8 mT`, from `1 Hz` to `500 Hz`. It adds closely spaced points from
`250-350 Hz` around the previously observed amplitude rolloff, permits at
least one settling cycle and five recorded cycles at the lowest frequencies,
and uses a short zero-field recovery between trials. The uniform `8 mT`
ceiling is selected because rotations about X or Y contain a Z component, and
the single Z coil measured approximately `8.4 mT` at `10 A`.
Rotations about Z use only the paired X/Y coils and may have additional
headroom, but keeping the same amplitude makes axis-to-axis bandwidth curves
directly comparable.

The four magnitude levels allow a dynamic calibration fit at every frequency:
`B_measured = G(f) * B_command`. The analyzer exports `G(f)`, its residual
error, and the correction `M(f) = 1/G(f)`. Large residuals or large
gain-versus-amplitude variation would indicate that a single
frequency-dependent correction is not sufficient.

For rotating fields, magnitude alone is incomplete: unequal component
response turns a circular command into an elliptical measured field. The
analyzer also exports component-wise X/Y/Z transfer fits and a circularity
ratio, defined as `minor component amplitude / major component amplitude`.
Circularity bandwidth is reported as a continuous usable band from low
frequency, because component responses can cross and create isolated
high-frequency points that temporarily look circular again.

## Dynamic Calibration In The GUI

After a `wideband` analysis, import this generated file from the GUI's
`Dynamic Calibration` tab:

```text
analysis/dynamic_calibration_profile.csv
```

The profile includes interpolated inputs for sinusoidal rotating fields:
component-wise command multipliers, relative phase advances, and the maximum
corrected X/Y/Z and rotating-plane field envelopes at each measured
frequency. The GUI graph displays these maximum envelopes through `500 Hz`,
and the Basic, Keyboard, and DualSense readouts use them when sinusoidal
correction is active.

The profile is tied to the five static calibration factors stored in the CSV.
If those hardware factors no longer match, the GUI refuses the import or
clears an already loaded profile when new factors are pushed.

Dynamic compensation uses the firmware `f2c` command and applies only to
sinusoidal rotating fields. Flash the matching `Teensy_Code2.ino` before
using an imported profile. Square-wave fields remain uncorrected until a
square-wave characterization is collected and analyzed separately.

To validate an imported profile against a new measured sweep:

```powershell
python calibration_tools\calibration_sequence.py --port COM8 --profile wideband --dynamic-profile calibration_tools\calibration_runs\<source_run>\analysis\dynamic_calibration_profile.csv
python calibration_tools\analyze_calibration.py calibration_tools\calibration_runs\<validation_run>
```

The validation run records the corrected output, so its residual component
gain and circularity curves show whether the profile has removed the
high-frequency amplitude loss and ellipticity. Trials above the imported
frequency-dependent corrected maximum are skipped automatically rather than
forcing saturated, non-circular output into the validation results.

For a second-stage corrected refinement sweep focused on the high-frequency
region, run:

```powershell
python calibration_tools\calibration_sequence.py --port COM8 --profile refine --dynamic-profile calibration_tools\calibration_runs\<source_run>\analysis\dynamic_calibration_profile.csv --dynamic-settle-s 0.3 --dynamic-record-s 1.0 --dynamic-cooldown-s 0.35
python calibration_tools\analyze_calibration.py calibration_tools\calibration_runs\<refinement_run>
```

`refine` runs corrected sinusoidal trials from `200-500 Hz` about the
principal axes plus `XY45`, the diagonal axis that exposed the present
high-frequency under-output. For each axis and frequency it selects several amplitude levels
up to the smaller of `8 mT` or `90%` of the imported profile's predicted
maximum. This captures amplitude-dependent under-output near the hardware
limit without repeatedly requesting a field already predicted to clip. With
the shortened timing arguments above, the default run is approximately
`7 minutes`.

To first reproduce the diagonal-axis result with a shorter run, where
`XY45` is rotation about `[0.7071, 0.7071, 0]`:

```powershell
python calibration_tools\calibration_sequence.py --port COM8 --profile refine --refine-axes XY45 --dynamic-profile calibration_tools\calibration_runs\<source_run>\analysis\dynamic_calibration_profile.csv --dynamic-settle-s 0.3 --dynamic-record-s 1.0 --dynamic-cooldown-s 0.35
```

Use `--refine-headroom 0.8` for a more conservative thermal/current margin,
or specify `--refine-axes XY45` for a quick targeted pass. To add wider
arbitrary-axis validation after the focused run, use
`--refine-axes X,Y,Z,XY45,XZ45,YZ45,XYZ`.
The analyzer writes `analysis/corrected_refinement_summary.csv` for these
compensated tests. It deliberately does not produce a directly importable
replacement profile from already compensated data; those residual results
are the input for an amplitude-dependent refinement model.

## MATLAB Analysis

The same run folder can be analyzed in MATLAB:

```matlab
analyze_calibration_matlab("calibration_tools/calibration_runs/calibration_YYYYMMDD_HHMMSS")
```

For a visual explanation of the individual-coil static calibration factors,
plot all 20 measured current points per coil with the fitted calibration lines:

```matlab
plot_individual_coil_calibration("calibration_tools/calibration_runs/calibration_20260525_133839")
```

This writes a calibration figure, residual figure, and MATLAB fit summary to
the run's `analysis_matlab` folder. The fit matches the Python analyzer:
`gain = sum(I .* B) / sum(I.^2)`, with `X/Y factor = 0.5 / gain` and
`Z factor = 1.0 / gain`.

After analyzing a `wideband` run, generate the dynamic response,
amplitude-linearity, and compensation-model plots:

```matlab
plot_wideband_response("calibration_tools/calibration_runs/calibration_YYYYMMDD_HHMMSS")
```

The compensation figure includes an empirical smooth equation in
`u = log10(f)` for each rotation axis. The pointwise
`analysis/dynamic_amplitude_fit.csv` table remains the more conservative
reference for eventual real-time compensation.

For an unattended export that writes the files and closes the MATLAB figures:

```matlab
plot_wideband_response("calibration_tools/calibration_runs/calibration_YYYYMMDD_HHMMSS", false)
```

To analyze one or more rotating-field CSV recordings made manually through
the GUI, run:

```matlab
analyze_gui_rotating_field_phase_aligned
```

Select the CSV file(s), then enter the requested magnitude, requested
frequency, and the same rotation axis vector used in the GUI, such as
`[0 1 0]` or `[1 0 1]`. The analyzer reproduces the Teensy's perpendicular
rotation basis for that axis, then reports `Bu` and `Bv` in the commanded
rotation plane and `Baxis` as leakage along the requested axis. It reads the
GUI's `CoilX_mT`, `CoilY_mT`, and `CoilZ_mT` values directly; no raw
sensor-axis remapping is required. It writes phase-aligned overlays, plane
and 3D trajectories, frequency checks, processed CSV files, and a combined
frequency-response summary when several recordings are selected.

For scripted use:

```matlab
files = "path/to/gui_recording.csv";
settings = table(8, 400, 1, 0, 1, ...
    'VariableNames', {'amplitude_mT','frequency_Hz','axis_x','axis_y','axis_z'});
analyze_gui_rotating_field_phase_aligned(files, settings)
```

For a large set of recordings, disable the five detailed images per file and
generate processed CSVs plus the combined frequency summary more quickly:

```matlab
analyze_gui_rotating_field_phase_aligned(files, settings, "output_folder", false)
```

## Outputs

Each run contains:

- `trial_manifest.csv`: metadata for every trial.
- `trial_csvs/*.csv`: full-rate TMAG data for each trial.
- `analysis/static_summary.csv`: static axis gains and suggested factors.
- `analysis/individual_coil_trials.csv`: measured fields for each single-coil direct-current trial.
- `analysis/individual_coil_calibration.csv`: fitted `mT/A` values and recommended firmware factors.
- `analysis/recommended_individual_coil_factors.json`: factors derived from individual coils.
- `analysis/dynamic_summary.csv`: actual frequency, gain, magnitude, leakage, sample rate.
- `analysis/hardware_limits.csv`: estimated usable frequency ranges.
- `analysis/bandwidth_summary.csv`: interpolated gain cutoff / knee estimates.
- `analysis/compensation_table.csv`: command-amplitude multipliers by frequency.
- `analysis/dynamic_amplitude_fit.csv`: per-frequency best-fit dynamic gain, fit residuals, variability across commanded magnitudes, and safe-envelope corrections.
- `analysis/component_frequency_fit.csv`: component-wise X/Y/Z dynamic gain and correction factors for rotating-field compensation.
- `analysis/dynamic_phase_alignment.csv`: frequency-dependent relative phase advances derived from simultaneous rotating-plane measurements.
- `analysis/dynamic_calibration_profile.csv`: GUI-importable sinusoidal correction profile and frequency-dependent maximum field envelope.
- `analysis/corrected_refinement_summary.csv`: residual output accuracy and circularity for a corrected `refine` or other imported-profile validation run.
- `analysis/rotating_field_circularity_limits.csv`: maximum frequencies meeting rotating-field circularity thresholds.
- `analysis/recommended_static_factors.json`: median recommended static calibration factors.
- `analysis_matlab/individual_coil_fit.png`: 20 measured points and fitted line for each physical coil.
- `analysis_matlab/individual_coil_residuals.png`: linear-fit residuals across the `+/-10 A` sweep.
- `analysis_matlab/individual_coil_calibration_matlab.csv`: MATLAB-computed fitted factors.
- `analysis_matlab/wideband_output_vs_frequency.png`: measured rotating magnitude curves for each command level and axis.
- `analysis_matlab/wideband_gain_vs_frequency.png`: normalized gain curves with the fitted gain across magnitudes.
- `analysis_matlab/wideband_circularity_vs_frequency.png`: circularity degradation versus frequency for each rotating plane.
- `analysis_matlab/wideband_component_response.png`: component-wise X/Y/Z transfer response and correction multipliers.
- `analysis_matlab/wideband_compensation_model.png`: frequency-dependent correction multiplier and smooth empirical equation.
- `analysis_matlab/wideband_linearity_axisX.png`, `axisY.png`, and `axisZ.png`: measured-versus-commanded line fits at representative frequencies.
- `analysis_matlab/wideband_frequency_model_matlab.csv`: smooth compensation-model coefficients and fit quality.

## Notes

- The Python analyzer is the easiest first choice because it is dependency-free.
- MATLAB is useful for plotting, filtering, and deeper signal inspection.
- For high-frequency trials, trust the CSV analysis more than the live GUI plot because the plot is decimated for display.
