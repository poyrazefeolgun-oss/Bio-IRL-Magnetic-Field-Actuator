function summaryAll = analyze_gui_rotating_field_phase_aligned(filePaths, settings, outputDir, exportDetailedFigures)
%ANALYZE_GUI_ROTATING_FIELD_PHASE_ALIGNED Analyze GUI-recorded rotating fields.
%
% Interactive use:
%   analyze_gui_rotating_field_phase_aligned
%
% Programmatic use:
%   files = "C:\path\recording.csv";
%   settings = table(8, 400, 1, 0, 1, ...
%       'VariableNames', {'amplitude_mT','frequency_Hz','axis_x','axis_y','axis_z'});
%   analyze_gui_rotating_field_phase_aligned(files, settings)
%   analyze_gui_rotating_field_phase_aligned(files, settings, "output", false)
%
% The GUI CSV already stores the field in coil/system coordinates:
%   CoilX_mT, CoilY_mT, CoilZ_mT
% No raw sensor remapping is applied in this analyzer.
%
% The rotation axis may be any nonzero vector, such as [1 0 1]. The
% analyzer mirrors the Teensy's basis construction:
%   n = normalized commanded rotation axis
%   u, v = perpendicular rotating-field basis vectors
%
% In this commanded basis, the ideal rotating field is:
%   Bu = A*cos(2*pi*f*t + phi)
%   Bv = s*A*sin(2*pi*f*t + phi)
%   Baxis = 0
% where A is the requested measured field amplitude, phi is phase-aligned
% for visualization, and s is fitted as +1 or -1.
%
% Legacy programmatic settings with plane = "XY", "XZ", or "YZ" are also
% accepted and map to axes Z, Y, and X respectively.
%
% Outputs:
%   - requested-frequency and actual-frequency phase-aligned overlays
%   - in-plane and 3D trajectories
%   - angle/frequency plot
%   - processed CSV per input file
%   - summary CSV and multi-file frequency-response plot
%
% This is intended for validating either uncorrected f2 output or the
% frequency-dependent f2c compensation imported in the GUI.

%% Configuration
DEFAULT_EXPECTED_AMPLITUDE_MT = 8.0;
DEFAULT_EXPECTED_HZ = 100.0;
DEFAULT_AXIS = [0, 1, 0];

TRIM_START_S = 0.25;
TRIM_END_S = 0.10;
REMOVE_DC_OFFSET = true;
USE_UNIFORM_RESAMPLE = true;
MIN_RESAMPLE_HZ = 2000.0;
SAMPLES_PER_CYCLE_TARGET = 10.0;
PLOT_SMOOTH_WINDOW_S = 0.0;
LOW_FREQ_PLOT_DURATION_S = 2.0;
HIGH_FREQ_NUM_CYCLES_TO_SHOW = 8.0;
CLOSE_FIGURES_AFTER_SAVE = true;

%% Select source files and output location
if nargin < 1 || isempty(filePaths)
    [selectedFiles, selectedFolder] = uigetfile("*.csv", ...
        "Select GUI field recording CSV file(s)", "MultiSelect", "on");
    if isequal(selectedFiles, 0)
        error("No file selected.");
    end
    if ischar(selectedFiles) || isstring(selectedFiles)
        selectedFiles = {char(selectedFiles)};
    end
    filePaths = string(fullfile(selectedFolder, selectedFiles));
else
    filePaths = string(filePaths);
    selectedFolder = fileparts(filePaths(1));
end

filePaths = filePaths(:);
if nargin < 3 || isempty(outputDir)
    outputDir = fullfile(selectedFolder, "gui_rotating_field_phase_aligned_analysis");
else
    outputDir = string(outputDir);
end
if ~exist(outputDir, "dir")
    mkdir(outputDir);
end

if nargin < 2
    settings = table;
end
if nargin < 4 || isempty(exportDetailedFigures)
    exportDetailedFigures = true;
end

summaryAll = table;

%% Analyze each recording
for fileIndex = 1:numel(filePaths)
    csvPath = filePaths(fileIndex);
    [~, fileStem, ~] = fileparts(csvPath);
    safeName = string(matlab.lang.makeValidName(fileStem));

    [expectedAmplitude_mT, requestedHz, axisInput] = getTrialSettings( ...
        settings, fileIndex, fileStem, DEFAULT_EXPECTED_AMPLITUDE_MT, ...
        DEFAULT_EXPECTED_HZ, DEFAULT_AXIS);
    [axisUnit, basisU, basisV] = firmwareRotationBasis(axisInput);
    axisText = formatVector(axisUnit);
    basisUText = formatVector(basisU);
    basisVText = formatVector(basisV);
    legacyPlane = cardinalPlaneLabel(axisUnit);

    fprintf("\n============================================\n");
    fprintf("Processing %d/%d: %s\n", fileIndex, numel(filePaths), csvPath);
    fprintf("Rotation axis n = %s | Command: %.3f mT at %.3f Hz\n", ...
        axisText, expectedAmplitude_mT, requestedHz);
    fprintf("Firmware basis u = %s | v = %s\n", basisUText, basisVText);
    fprintf("============================================\n");

    raw = readtable(csvPath, "VariableNamingRule", "preserve");
    [t, Bx, By, Bz] = readGuiFieldTable(raw);
    rawSampleRate_Hz = 1 / median(diff(t), "omitnan");
    fprintf("Loaded %d samples over %.4f s at approximately %.1f Hz.\n", ...
        numel(t), t(end), rawSampleRate_Hz);

    keep = t >= TRIM_START_S & t <= (t(end) - TRIM_END_S);
    if nnz(keep) < 20
        error("Trim settings remove too much of %s.", csvPath);
    end
    t = t(keep);
    Bx = Bx(keep);
    By = By(keep);
    Bz = Bz(keep);
    t = t - t(1);

    if USE_UNIFORM_RESAMPLE
        targetRate_Hz = min(rawSampleRate_Hz, ...
            max(MIN_RESAMPLE_HZ, SAMPLES_PER_CYCLE_TARGET * requestedHz));
        tUniform = (0 : 1 / targetRate_Hz : t(end)).';
        Bx = interp1(t, Bx, tUniform, "linear");
        By = interp1(t, By, tUniform, "linear");
        Bz = interp1(t, Bz, tUniform, "linear");
        t = tUniform;
        fprintf("Resampled uniformly at %.1f Hz.\n", targetRate_Hz);
    else
        targetRate_Hz = rawSampleRate_Hz;
    end

    offsets = [0, 0, 0];
    if REMOVE_DC_OFFSET
        offsets = [mean(Bx, "omitnan"), mean(By, "omitnan"), mean(Bz, "omitnan")];
        Bx = Bx - offsets(1);
        By = By - offsets(2);
        Bz = Bz - offsets(3);
    end

    [Bu, Bv, Baxis] = projectOntoRotationBasis(Bx, By, Bz, axisUnit, basisU, basisV);
    planeMagnitude = hypot(Bu, Bv);
    magnitude3D = sqrt(Bx.^2 + By.^2 + Bz.^2);

    theta = unwrap(atan2(Bv, Bu));
    thetaFitParameters = polyfit(t, theta, 1);
    actualHzSigned = thetaFitParameters(1) / (2 * pi);
    actualHz = abs(actualHzSigned);
    frequencyErrorPct = 100 * (actualHz - requestedHz) / requestedHz;
    fprintf("Measured frequency: %.5f Hz | error: %+.3f %%\n", actualHz, frequencyErrorPct);

    requestedFit = fitExpectedBasisField(t, Bu, Bv, Baxis, ...
        expectedAmplitude_mT, requestedHz, axisUnit, basisU, basisV);
    actualFit = fitExpectedBasisField(t, Bu, Bv, Baxis, ...
        expectedAmplitude_mT, actualHz, axisUnit, basisU, basisV);

    [ampU, phaseU] = fitHarmonic(t, Bu, actualHz);
    [ampV, phaseV] = fitHarmonic(t, Bv, actualHz);
    [axisAmp, ~] = fitHarmonic(t, Baxis, actualHz);
    expectedRelativePhase = -actualFit.rotationSign * pi / 2;
    relativePhaseErrorDeg = rad2deg(wrapAngle(phaseV - phaseU - expectedRelativePhase));
    circularity = min(ampU, ampV) / max(ampU, ampV);

    fprintf("Measured amplitudes: Bu=%.4f mT | Bv=%.4f mT | Baxis leakage=%.4f mT\n", ...
        ampU, ampV, axisAmp);
    fprintf("Circularity: %.4f | relative phase error: %+.3f deg\n", ...
        circularity, relativePhaseErrorDeg);
    fprintf("Actual-frequency ideal-field RMSE: %.4f mT\n", actualFit.rmse_mT);

    if PLOT_SMOOTH_WINDOW_S > 0
        smoothCount = max(1, round(PLOT_SMOOTH_WINDOW_S * targetRate_Hz));
        BxPlot = movmean(Bx, smoothCount);
        ByPlot = movmean(By, smoothCount);
        BzPlot = movmean(Bz, smoothCount);
    else
        BxPlot = Bx;
        ByPlot = By;
        BzPlot = Bz;
    end
    [BuPlot, BvPlot, BaxisPlot] = projectOntoRotationBasis( ...
        BxPlot, ByPlot, BzPlot, axisUnit, basisU, basisV);

    if requestedHz <= 10
        tPlotEnd = min(t(end), LOW_FREQ_PLOT_DURATION_S);
    else
        tPlotEnd = min(t(end), HIGH_FREQ_NUM_CYCLES_TO_SHOW / requestedHz);
    end
    plotMask = t <= tPlotEnd;
    yMax = 1.15 * max([expectedAmplitude_mT; abs(BuPlot(plotMask)); abs(BvPlot(plotMask)); ...
        abs(BaxisPlot(plotMask))], [], "omitnan");
    yMax = max(yMax, expectedAmplitude_mT * 1.05);

    axisTag = matlab.lang.makeValidName(sprintf("axis_%g_%g_%g", axisUnit));
    testLabel = sprintf("%gmT_%gHz_%s", expectedAmplitude_mT, requestedHz, axisTag);

    if exportDetailedFigures
        fig1 = overlayFigure(t, plotMask, BuPlot, BvPlot, BaxisPlot, requestedFit, ...
        yMax, ...
        sprintf("%s | Requested-frequency expected field", fileStem), ...
        sprintf("Axis %s | requested %.3f Hz | fitted phase %.3f rad | sign %+d | RMSE %.3f mT", ...
        axisText, requestedHz, requestedFit.phaseRad, requestedFit.rotationSign, requestedFit.rmse_mT), ...
        "#C23B22");
    exportgraphics(fig1, fullfile(outputDir, safeName + "_" + testLabel + ...
        "_requested_frequency_overlay.png"), "Resolution", 220);

    fig2 = overlayFigure(t, plotMask, BuPlot, BvPlot, BaxisPlot, actualFit, ...
        yMax, ...
        sprintf("%s | Actual-frequency expected field", fileStem), ...
        sprintf("Axis %s | actual %.3f Hz | fitted phase %.3f rad | sign %+d | RMSE %.3f mT", ...
        axisText, actualHz, actualFit.phaseRad, actualFit.rotationSign, actualFit.rmse_mT), ...
        "#2864C7");
    exportgraphics(fig2, fullfile(outputDir, safeName + "_" + testLabel + ...
        "_actual_frequency_overlay.png"), "Resolution", 220);

    idealTheta = linspace(0, 2 * pi, 361).';
    idealBu = expectedAmplitude_mT * cos(idealTheta);
    idealBv = actualFit.rotationSign * expectedAmplitude_mT * sin(idealTheta);
    [idealBx, idealBy, idealBz] = reconstructFromRotationBasis( ...
        idealBu, idealBv, zeros(size(idealBu)), axisUnit, basisU, basisV);

    fig3 = figure("Color", "w", "Name", safeName + "_plane_trajectory");
    hold on; grid on; axis equal;
    plot(Bu, Bv, "Color", [0.12, 0.12, 0.12], "LineWidth", 0.8);
    plot(idealBu, idealBv, "--", "Color", [0.16, 0.39, 0.78], "LineWidth", 1.8);
    xlabel("Bu (mT)");
    ylabel("Bv (mT)");
    title(sprintf("%s trajectory | rotation axis %s | requested %.3f mT at %.3f Hz", ...
        fileStem, axisText, expectedAmplitude_mT, requestedHz), "Interpreter", "none");
    legend("Measured", "Ideal requested field", "Location", "best");
    hideFigureToolbars(fig3);
    exportgraphics(fig3, fullfile(outputDir, safeName + "_" + testLabel + ...
        "_plane_trajectory.png"), "Resolution", 220);

    fig4 = figure("Color", "w", "Name", safeName + "_3D_trajectory");
    hold on; grid on; axis equal; view(3);
    plot3(Bx, By, Bz, "Color", [0.12, 0.12, 0.12], "LineWidth", 0.8);
    plot3(idealBx, idealBy, idealBz, "--", ...
        "Color", [0.16, 0.39, 0.78], "LineWidth", 1.8);
    xlabel("Bx (mT)"); ylabel("By (mT)"); zlabel("Bz (mT)");
    title(sprintf("%s | measured vs ideal 3D trajectory | axis %s", fileStem, axisText), ...
        "Interpreter", "none");
    legend("Measured", "Ideal requested field", "Location", "best");
    hideFigureToolbars(fig4);
    exportgraphics(fig4, fullfile(outputDir, safeName + "_" + testLabel + ...
        "_3D_trajectory.png"), "Resolution", 220);

    fig5 = figure("Color", "w", "Name", safeName + "_angle_frequency");
    angleLayout = tiledlayout(fig5, 2, 1, "TileSpacing", "compact", "Padding", "compact");
    title(angleLayout, sprintf("%s | angular frequency estimate", fileStem), "Interpreter", "none");
    nexttile;
    hold on; grid on;
    plot(t, theta, "k", "LineWidth", 1.0);
    plot(t, polyval(thetaFitParameters, t), "r--", "LineWidth", 1.5);
    ylabel("Angle (rad)");
    legend("Measured angle", "Linear fit", "Location", "best");
    nexttile;
    hold on; grid on;
    instantHz = [NaN; abs(diff(theta) ./ diff(t) / (2 * pi))];
    plot(t, instantHz, "Color", [0.12, 0.12, 0.12], "LineWidth", 0.8);
    yline(requestedHz, "r--", "Requested", "LineWidth", 1.4);
    yline(actualHz, "b--", "Estimated", "LineWidth", 1.4);
    xlabel("Time (s)"); ylabel("Frequency (Hz)");
    ylim([0, max([1, requestedHz * 2, actualHz * 2])]);
    hideFigureToolbars(fig5);
        exportgraphics(fig5, fullfile(outputDir, safeName + "_" + testLabel + ...
            "_angle_frequency.png"), "Resolution", 220);

        if CLOSE_FIGURES_AFTER_SAVE
            close([fig1, fig2, fig3, fig4, fig5]);
        end
    end

    processed = table(t, Bx, By, Bz, Bu, Bv, Baxis, planeMagnitude, magnitude3D, ...
        requestedFit.Bx, requestedFit.By, requestedFit.Bz, ...
        actualFit.Bx, actualFit.By, actualFit.Bz, theta, ...
        'VariableNames', {'t_s','Bx_mT','By_mT','Bz_mT','Bu_mT','Bv_mT','Baxis_mT', ...
        'rotation_plane_magnitude_mT','magnitude_3D_mT', ...
        'Bx_expected_requested_Hz_mT','By_expected_requested_Hz_mT', ...
        'Bz_expected_requested_Hz_mT','Bx_expected_actual_Hz_mT', ...
        'By_expected_actual_Hz_mT','Bz_expected_actual_Hz_mT','plane_angle_rad'});
    writetable(processed, fullfile(outputDir, safeName + "_" + testLabel + "_processed.csv"));

    row = table(string(fileStem), string(axisText), legacyPlane, ...
        axisUnit(1), axisUnit(2), axisUnit(3), ...
        basisU(1), basisU(2), basisU(3), basisV(1), basisV(2), basisV(3), ...
        expectedAmplitude_mT, requestedHz, ...
        actualHz, frequencyErrorPct, rawSampleRate_Hz, targetRate_Hz, ...
        requestedFit.phaseRad, actualFit.phaseRad, actualFit.rotationSign, ...
        requestedFit.rmse_mT, actualFit.rmse_mT, ampU, ampV, axisAmp, ...
        ampU / expectedAmplitude_mT, ampV / expectedAmplitude_mT, ...
        mean(planeMagnitude, "omitnan"), median(planeMagnitude, "omitnan"), ...
        std(planeMagnitude, "omitnan"), circularity, relativePhaseErrorDeg, ...
        offsets(1), offsets(2), offsets(3), ...
        'VariableNames', {'filename','axis_label','legacy_cardinal_plane', ...
        'axis_x','axis_y','axis_z','basis_u_x','basis_u_y','basis_u_z', ...
        'basis_v_x','basis_v_y','basis_v_z','expected_amplitude_mT', ...
        'requested_Hz','actual_Hz','frequency_error_percent','raw_sample_rate_Hz', ...
        'analysis_sample_rate_Hz','phase_requested_Hz_rad','phase_actual_Hz_rad', ...
        'rotation_sign','requested_Hz_RMSE_mT','actual_Hz_RMSE_mT', ...
        'Bu_amp_mT','Bv_amp_mT','Baxis_leakage_amp_mT', ...
        'Bu_gain','Bv_gain','mean_plane_magnitude_mT', ...
        'median_plane_magnitude_mT','std_plane_magnitude_mT','circularity_ratio', ...
        'relative_phase_error_deg','dc_offset_x_mT','dc_offset_y_mT','dc_offset_z_mT'});
    summaryAll = [summaryAll; row]; %#ok<AGROW>

end

summaryPath = fullfile(outputDir, "gui_rotating_field_phase_aligned_summary.csv");
writetable(summaryAll, summaryPath);
if height(summaryAll) > 1
    summaryFig = summaryAcrossFrequencyFigure(summaryAll);
    hideFigureToolbars(summaryFig);
    exportgraphics(summaryFig, fullfile(outputDir, "gui_rotating_field_frequency_summary.png"), ...
        "Resolution", 250);
    if CLOSE_FIGURES_AFTER_SAVE
        close(summaryFig);
    end
end

fprintf("\nAnalysis complete.\nOutput folder: %s\nSummary file: %s\n", outputDir, summaryPath);
disp(summaryAll);
end

%% Local functions
function [amplitude_mT, frequency_Hz, axisVector] = getTrialSettings( ...
    settings, rowIndex, fileStem, defaultAmplitude, defaultFrequency, defaultAxis)
    if ~isempty(settings) && height(settings) >= rowIndex
        amplitude_mT = tableNumericValue(settings, rowIndex, ...
            ["amplitude_mT", "expected_amplitude_mT"], defaultAmplitude);
        frequency_Hz = tableNumericValue(settings, rowIndex, ...
            ["frequency_Hz", "requested_Hz"], defaultFrequency);
        axisVector = tableAxisValue(settings, rowIndex, defaultAxis);
    else
        answers = inputdlg( ...
            {"Requested measured amplitude (mT)", "Requested frequency (Hz)", ...
            "Rotation axis vector [x y z]"}, ...
            "Test settings: " + string(fileStem), [1, 45], ...
            {num2str(defaultAmplitude), num2str(defaultFrequency), formatVector(defaultAxis)});
        if isempty(answers)
            error("Input cancelled.");
        end
        amplitude_mT = str2double(answers{1});
        frequency_Hz = str2double(answers{2});
        axisVector = parseAxisVector(answers{3});
    end
    if ~isfinite(amplitude_mT) || amplitude_mT <= 0
        error("Requested amplitude must be positive.");
    end
    if ~isfinite(frequency_Hz) || frequency_Hz <= 0
        error("Requested frequency must be positive.");
    end
    if any(~isfinite(axisVector)) || norm(axisVector) < 1e-10
        error("Rotation axis must be a finite, nonzero vector.");
    end
end

function value = tableNumericValue(settings, rowIndex, names, fallback)
    value = fallback;
    available = string(settings.Properties.VariableNames);
    for name = names
        if any(available == name)
            value = double(settings.(name)(rowIndex));
            return;
        end
    end
end

function axisVector = tableAxisValue(settings, rowIndex, fallback)
    available = string(settings.Properties.VariableNames);
    if all(ismember(["axis_x", "axis_y", "axis_z"], available))
        axisVector = [double(settings.axis_x(rowIndex)), double(settings.axis_y(rowIndex)), ...
            double(settings.axis_z(rowIndex))];
        return;
    end
    if any(available == "axis_vector")
        axisVector = parseAxisVector(settings.axis_vector(rowIndex));
        return;
    end
    if any(available == "plane")
        axisVector = legacyPlaneToAxis(string(settings.plane(rowIndex)));
        return;
    end
    axisVector = fallback;
end

function axisVector = parseAxisVector(value)
    if isnumeric(value)
        axisVector = double(value(:).');
    else
        cleaned = regexprep(string(value), "[\[\]\(\),;]", " ");
        axisVector = sscanf(char(cleaned), "%f").';
    end
    if numel(axisVector) ~= 3
        error("Rotation axis must contain three numbers, such as [1 0 1].");
    end
end

function axisVector = legacyPlaneToAxis(plane)
    switch upper(strtrim(plane))
        case "XY"
            axisVector = [0, 0, 1];
        case "XZ"
            axisVector = [0, 1, 0];
        case "YZ"
            axisVector = [1, 0, 0];
        otherwise
            error("Legacy plane must be XY, XZ, or YZ.");
    end
end

function [t, Bx, By, Bz] = readGuiFieldTable(raw)
    tName = findVariable(raw, ["t_s", "Time_s", "time_s"]);
    xName = findVariable(raw, ["CoilX_mT", "Bx_mT", "X_mT"]);
    yName = findVariable(raw, ["CoilY_mT", "By_mT", "Y_mT"]);
    zName = findVariable(raw, ["CoilZ_mT", "Bz_mT", "Z_mT"]);
    t = double(raw.(tName));
    t = t - t(1);
    Bx = double(raw.(xName));
    By = double(raw.(yName));
    Bz = double(raw.(zName));
    good = isfinite(t) & isfinite(Bx) & isfinite(By) & isfinite(Bz);
    t = t(good); Bx = Bx(good); By = By(good); Bz = Bz(good);
    if numel(t) < 20 || t(end) <= 0
        error("CSV does not contain sufficient valid field samples.");
    end
end

function varName = findVariable(raw, candidates)
    names = string(raw.Properties.VariableNames);
    for candidate = candidates
        match = find(strcmpi(names, candidate), 1);
        if ~isempty(match)
            varName = names(match);
            return;
        end
    end
    normalizedNames = lower(regexprep(names, "[^a-zA-Z0-9]", ""));
    normalizedCandidates = lower(regexprep(candidates, "[^a-zA-Z0-9]", ""));
    for candidate = normalizedCandidates
        match = find(normalizedNames == candidate, 1);
        if ~isempty(match)
            varName = names(match);
            return;
        end
    end
    error("Missing CSV column. Tried: %s", strjoin(candidates, ", "));
end

function [axisUnit, basisU, basisV] = firmwareRotationBasis(axisVector)
    axisUnit = axisVector / norm(axisVector);
    if abs(axisUnit(1)) < 0.9
        helper = [1, 0, 0];
    else
        helper = [0, 0, 1];
    end
    basisU = cross(axisUnit, helper);
    basisU = basisU / norm(basisU);
    basisV = cross(axisUnit, basisU);
end

function [Bu, Bv, Baxis] = projectOntoRotationBasis(Bx, By, Bz, axisUnit, basisU, basisV)
    field = [Bx, By, Bz];
    Bu = field * basisU.';
    Bv = field * basisV.';
    Baxis = field * axisUnit.';
end

function [Bx, By, Bz] = reconstructFromRotationBasis(Bu, Bv, Baxis, axisUnit, basisU, basisV)
    field = Bu * basisU + Bv * basisV + Baxis * axisUnit;
    Bx = field(:, 1);
    By = field(:, 2);
    Bz = field(:, 3);
end

function text = formatVector(vector)
    text = sprintf("[%.4g %.4g %.4g]", vector(1), vector(2), vector(3));
end

function plane = cardinalPlaneLabel(axisUnit)
    if norm(axisUnit - [0, 0, 1]) < 1e-8 || norm(axisUnit + [0, 0, 1]) < 1e-8
        plane = "XY";
    elseif norm(axisUnit - [0, 1, 0]) < 1e-8 || norm(axisUnit + [0, 1, 0]) < 1e-8
        plane = "XZ";
    elseif norm(axisUnit - [1, 0, 0]) < 1e-8 || norm(axisUnit + [1, 0, 0]) < 1e-8
        plane = "YZ";
    else
        plane = "custom";
    end
end

function fit = fitExpectedBasisField(t, Bu, Bv, Baxis, amplitude, frequency_Hz, ...
    axisUnit, basisU, basisV)
    omegaT = 2 * pi * frequency_Hz * t;
    c = cos(omegaT);
    s = sin(omegaT);
    bestRmse = inf;
    for rotationSign = [1, -1]
        scoreCos = sum(Bu .* c + rotationSign * Bv .* s, "omitnan");
        scoreSin = sum(-Bu .* s + rotationSign * Bv .* c, "omitnan");
        phaseRad = atan2(scoreSin, scoreCos);
        BuExpected = amplitude * cos(omegaT + phaseRad);
        BvExpected = rotationSign * amplitude * sin(omegaT + phaseRad);
        errorValues = [Bu - BuExpected; Bv - BvExpected; Baxis];
        rmse = sqrt(mean(errorValues.^2, "omitnan"));
        if rmse < bestRmse
            bestRmse = rmse;
            fit.phaseRad = phaseRad;
            fit.rotationSign = rotationSign;
            fit.rmse_mT = rmse;
            fit.Bu = BuExpected;
            fit.Bv = BvExpected;
        end
    end
    [fit.Bx, fit.By, fit.Bz] = reconstructFromRotationBasis( ...
        fit.Bu, fit.Bv, zeros(size(t)), axisUnit, basisU, basisV);
end

function [amplitude, phaseRad] = fitHarmonic(t, values, frequency_Hz)
    design = [cos(2 * pi * frequency_Hz * t), sin(2 * pi * frequency_Hz * t), ones(size(t))];
    coefficients = design \ values;
    amplitude = hypot(coefficients(1), coefficients(2));
    phaseRad = atan2(-coefficients(2), coefficients(1));
end

function wrapped = wrapAngle(value)
    wrapped = mod(value + pi, 2 * pi) - pi;
end

function fig = overlayFigure(t, plotMask, Bu, Bv, Baxis, fit, ...
    yMax, titleText, subtitleText, expectedColor)
    fig = figure("Color", "w");
    layout = tiledlayout(fig, 3, 1, "TileSpacing", "compact", "Padding", "compact");
    title(layout, titleText + newline + subtitleText, "Interpreter", "none");
    measured = {Bu, Bv, Baxis};
    expected = {fit.Bu, fit.Bv, zeros(size(t))};
    labels = {"Bu", "Bv", "Baxis"};
    for index = 1:3
        nexttile;
        hold on; grid on;
        plot(t(plotMask), measured{index}(plotMask), "k", "LineWidth", 1.1);
        plot(t(plotMask), expected{index}(plotMask), "--", ...
            "Color", expectedColor, "LineWidth", 1.8);
        ylabel(labels{index} + " (mT)");
        ylim([-yMax, yMax]);
        if index == 1
            legend("Measured", "Ideal requested field", "Location", "best");
        end
        if index == 3
            xlabel("Time (s)");
        end
    end
    hideFigureToolbars(fig);
end

function fig = summaryAcrossFrequencyFigure(summary)
    fig = figure("Color", "w", "Name", "GUI rotating field frequency summary", ...
        "Position", [80, 80, 1250, 760]);
    layout = tiledlayout(fig, 2, 2, "TileSpacing", "compact", "Padding", "compact");
    title(layout, "GUI Recording Validation Across Frequency", "FontWeight", "bold");
    axes = unique(summary.axis_label, "stable");
    colors = lines(numel(axes));

    ax1 = nexttile; hold(ax1, "on"); grid(ax1, "on");
    ax2 = nexttile; hold(ax2, "on"); grid(ax2, "on");
    ax3 = nexttile; hold(ax3, "on"); grid(ax3, "on");
    ax4 = nexttile; hold(ax4, "on"); grid(ax4, "on");
    for index = 1:numel(axes)
        rows = sortrows(summary(summary.axis_label == axes(index), :), "requested_Hz");
        color = colors(index, :);
        plot(ax1, rows.requested_Hz, rows.Bu_amp_mT, "-o", ...
            "Color", color, "LineWidth", 1.6, "DisplayName", axes(index) + " Bu");
        plot(ax1, rows.requested_Hz, rows.Bv_amp_mT, "--s", ...
            "Color", color, "LineWidth", 1.6, "DisplayName", axes(index) + " Bv");
        plot(ax2, rows.requested_Hz, rows.circularity_ratio, "-o", ...
            "Color", color, "LineWidth", 1.6, "DisplayName", axes(index));
        plot(ax3, rows.requested_Hz, rows.relative_phase_error_deg, "-o", ...
            "Color", color, "LineWidth", 1.6, "DisplayName", axes(index));
        plot(ax4, rows.requested_Hz, rows.actual_Hz - rows.requested_Hz, "-o", ...
            "Color", color, "LineWidth", 1.6, "DisplayName", axes(index));
    end
    xlabel(ax1, "Requested frequency (Hz)"); ylabel(ax1, "Measured amplitude (mT)");
    title(ax1, "In-plane component amplitudes"); legend(ax1, "Location", "best");
    xlabel(ax2, "Requested frequency (Hz)"); ylabel(ax2, "Minor / major amplitude");
    title(ax2, "Circularity"); yline(ax2, 0.9, "k--", "0.90"); ylim(ax2, [0, 1.05]);
    xlabel(ax3, "Requested frequency (Hz)"); ylabel(ax3, "Error (deg)");
    title(ax3, "Relative component phase error"); yline(ax3, 0, "k:");
    xlabel(ax4, "Requested frequency (Hz)"); ylabel(ax4, "Actual - requested (Hz)");
    title(ax4, "Frequency error"); yline(ax4, 0, "k:");
end

function hideFigureToolbars(fig)
    axesHandles = findall(fig, "Type", "axes");
    for index = 1:numel(axesHandles)
        axesHandles(index).Toolbar.Visible = "off";
    end
end
