function modelSummary = plot_wideband_response(runDir, keepFigures)
% Plot sinusoidal rotating-field bandwidth data and dynamic calibration fits.
%
% Run analyze_calibration.py first. For every axis and frequency, the Python
% analyzer fits the amplitude relation through zero:
%
%   B_measured = G(f) * B_command
%   B_command  = M(f) * B_target, where M(f) = 1 / G(f)
%
% This function visualizes the measured data, the per-frequency fits, and an
% empirical cubic model of M(f) in u = log10(f). Use the measured fit table
% or interpolation for final control logic unless the smooth model fits well.
%
% Usage:
%   plot_wideband_response( ...
%       "calibration_runs/calibration_YYYYMMDD_HHMMSS")
%   plot_wideband_response( ...
%       "calibration_runs/calibration_YYYYMMDD_HHMMSS", false) % batch export
%
% Outputs are written to runDir/analysis_matlab:
%   wideband_output_vs_frequency.png / .pdf
%   wideband_gain_vs_frequency.png / .pdf
%   wideband_circularity_vs_frequency.png / .pdf
%   wideband_component_response.png / .pdf
%   wideband_compensation_model.png / .pdf
%   wideband_linearity_axisX.png / axisY.png / axisZ.png
%   wideband_frequency_model_matlab.csv

if nargin < 1 || strlength(string(runDir)) == 0
    runDir = uigetdir(pwd, 'Select wideband calibration run folder');
    if isequal(runDir, 0)
        error('No run folder selected.');
    end
end
if nargin < 2
    keepFigures = true;
end

runDir = char(runDir);
dynamicPath = fullfile(runDir, 'analysis', 'dynamic_summary.csv');
fitPath = fullfile(runDir, 'analysis', 'dynamic_amplitude_fit.csv');
componentPath = fullfile(runDir, 'analysis', 'component_frequency_fit.csv');
if ~isfile(dynamicPath) || ~isfile(fitPath) || ~isfile(componentPath)
    error([ ...
        'Missing dynamic analysis tables. Run analyze_calibration.py on ' ...
        'this calibration folder before generating MATLAB plots.']);
end

dynamic = readtable(dynamicPath, 'TextType', 'string');
fits = readtable(fitPath, 'TextType', 'string');
components = readtable(componentPath, 'TextType', 'string');
dynamic = dynamic(dynamic.waveform == "sinusoid", :);
fits = fits(fits.waveform == "sinusoid", :);
components = components(components.waveform == "sinusoid", :);
if isempty(dynamic) || isempty(fits)
    error('No sinusoidal dynamic results found in this run.');
end

axesList = ["X", "Y", "Z"];
ampLevels = sort(unique(dynamic.amp_cmd_mT));
ampColors = lines(numel(ampLevels));
outputDir = fullfile(runDir, 'analysis_matlab');
if ~exist(outputDir, 'dir')
    mkdir(outputDir);
end

outputFig = figure( ...
    'Color', 'white', ...
    'Name', 'Wideband Output Magnitude', ...
    'Position', [60, 70, 1420, 480]);
outputLayout = tiledlayout(outputFig, 1, 3, ...
    'TileSpacing', 'compact', 'Padding', 'compact');
title(outputLayout, ...
    'Sinusoidal Rotating Fields: Measured Magnitude Versus Frequency', ...
    'FontWeight', 'bold');

gainFig = figure( ...
    'Color', 'white', ...
    'Name', 'Wideband Gain', ...
    'Position', [70, 80, 1420, 480]);
gainLayout = tiledlayout(gainFig, 1, 3, ...
    'TileSpacing', 'compact', 'Padding', 'compact');
title(gainLayout, ...
    'Dynamic Gain by Command Magnitude and Per-Frequency Linear Fit', ...
    'FontWeight', 'bold');

for axisIndex = 1:numel(axesList)
    axisName = axesList(axisIndex);
    axisRows = dynamic(dynamic.axis == axisName, :);
    fitRows = sortrows(fits(fits.axis == axisName, :), 'hz');

    axOutput = nexttile(outputLayout);
    axOutput.Toolbar.Visible = 'off';
    hold(axOutput, 'on');
    axGain = nexttile(gainLayout);
    axGain.Toolbar.Visible = 'off';
    hold(axGain, 'on');

    if isempty(axisRows)
        text(axOutput, 0.5, 0.5, 'No data', 'Units', 'normalized', ...
            'HorizontalAlignment', 'center');
        text(axGain, 0.5, 0.5, 'No data', 'Units', 'normalized', ...
            'HorizontalAlignment', 'center');
        title(axOutput, sprintf('Rotation about %s', axisName));
        title(axGain, sprintf('Rotation about %s', axisName));
        continue;
    end

    for ampIndex = 1:numel(ampLevels)
        amp = ampLevels(ampIndex);
        rows = sortrows(axisRows(axisRows.amp_cmd_mT == amp, :), 'hz_cmd');
        if isempty(rows)
            continue;
        end
        label = sprintf('Command = %g mT', amp);
        semilogx(axOutput, rows.hz_cmd, rows.plane_mag_median_mT, '-o', ...
            'Color', ampColors(ampIndex, :), ...
            'MarkerFaceColor', ampColors(ampIndex, :), ...
            'LineWidth', 1.15, ...
            'MarkerSize', 4, ...
            'DisplayName', label);
        semilogx(axGain, rows.hz_cmd, rows.gain_median, '-o', ...
            'Color', ampColors(ampIndex, :), ...
            'MarkerFaceColor', ampColors(ampIndex, :), ...
            'LineWidth', 1.0, ...
            'MarkerSize', 4, ...
            'DisplayName', label);
    end

    if ~isempty(fitRows)
        semilogx(axGain, fitRows.hz, fitRows.gain_fit_mT_per_command_mT, ...
            'k-', 'LineWidth', 2.0, 'DisplayName', 'Fit across amplitudes');
    end
    yline(axGain, 1.0, 'k:', 'Commanded = measured', ...
        'HandleVisibility', 'off', 'LabelHorizontalAlignment', 'left');
    configureFrequencyAxes(axOutput, sprintf('Rotation about %s', axisName), ...
        'Measured rotating magnitude (mT)');
    configureFrequencyAxes(axGain, sprintf('Rotation about %s', axisName), ...
        'Measured / commanded magnitude');
    if axisIndex == 1
        legend(axOutput, 'Location', 'southwest', 'FontSize', 8);
        legend(axGain, 'Location', 'southwest', 'FontSize', 8);
    end
end

exportgraphics(outputFig, fullfile(outputDir, 'wideband_output_vs_frequency.png'), ...
    'Resolution', 300);
exportgraphics(outputFig, fullfile(outputDir, 'wideband_output_vs_frequency.pdf'), ...
    'ContentType', 'vector');
exportgraphics(gainFig, fullfile(outputDir, 'wideband_gain_vs_frequency.png'), ...
    'Resolution', 300);
exportgraphics(gainFig, fullfile(outputDir, 'wideband_gain_vs_frequency.pdf'), ...
    'ContentType', 'vector');
if ~keepFigures
    close(outputFig);
    close(gainFig);
end

circularityFig = figure( ...
    'Color', 'white', ...
    'Name', 'Rotating Field Circularity', ...
    'Position', [75, 85, 1420, 480]);
circularityLayout = tiledlayout(circularityFig, 1, 3, ...
    'TileSpacing', 'compact', 'Padding', 'compact');
title(circularityLayout, ...
    'Rotating-Field Circularity: Minor Component Amplitude / Major Component Amplitude', ...
    'FontWeight', 'bold');
for axisIndex = 1:numel(axesList)
    axisName = axesList(axisIndex);
    axisRows = dynamic(dynamic.axis == axisName, :);
    ax = nexttile(circularityLayout);
    ax.Toolbar.Visible = 'off';
    hold(ax, 'on');
    for ampIndex = 1:numel(ampLevels)
        amp = ampLevels(ampIndex);
        rows = sortrows(axisRows(axisRows.amp_cmd_mT == amp, :), 'hz_cmd');
        if isempty(rows)
            continue;
        end
        semilogx(ax, rows.hz_cmd, rows.circularity_ratio, '-o', ...
            'Color', ampColors(ampIndex, :), ...
            'MarkerFaceColor', ampColors(ampIndex, :), ...
            'LineWidth', 1.1, ...
            'MarkerSize', 4, ...
            'DisplayName', sprintf('Command = %g mT', amp));
    end
    yline(ax, 0.90, 'k--', '0.90', 'HandleVisibility', 'off');
    yline(ax, 0.80, 'k:', '0.80', 'HandleVisibility', 'off');
    configureFrequencyAxes(ax, sprintf('Rotation about %s', axisName), ...
        'Circularity ratio (1 = circle)');
    ylim(ax, [0, 1.05]);
    if axisIndex == 1
        legend(ax, 'Location', 'southwest', 'FontSize', 8);
    end
end
exportgraphics(circularityFig, fullfile(outputDir, 'wideband_circularity_vs_frequency.png'), ...
    'Resolution', 300);
exportgraphics(circularityFig, fullfile(outputDir, 'wideband_circularity_vs_frequency.pdf'), ...
    'ContentType', 'vector');
if ~keepFigures
    close(circularityFig);
end

componentFig = figure( ...
    'Color', 'white', ...
    'Name', 'Physical Component Response', ...
    'Position', [80, 90, 1100, 480]);
componentLayout = tiledlayout(componentFig, 1, 2, ...
    'TileSpacing', 'compact', 'Padding', 'compact');
title(componentLayout, ...
    'Physical Axis Transfer Fits Used to Build Rotating Fields', ...
    'FontWeight', 'bold');
componentAxes = ["X", "Y", "Z"];
componentColors = [
    0.04, 0.43, 0.72;
    0.10, 0.63, 0.30;
    0.86, 0.30, 0.10
];
componentGainAx = nexttile(componentLayout);
componentGainAx.Toolbar.Visible = 'off';
hold(componentGainAx, 'on');
componentMultiplierAx = nexttile(componentLayout);
componentMultiplierAx.Toolbar.Visible = 'off';
hold(componentMultiplierAx, 'on');
for componentIndex = 1:numel(componentAxes)
    componentName = componentAxes(componentIndex);
    rows = sortrows(components(components.component_axis == componentName, :), 'hz');
    if isempty(rows)
        continue;
    end
    semilogx(componentGainAx, rows.hz, rows.component_gain_fit, '-o', ...
        'Color', componentColors(componentIndex, :), ...
        'MarkerFaceColor', componentColors(componentIndex, :), ...
        'LineWidth', 1.2, 'MarkerSize', 4, ...
        'DisplayName', sprintf('%s-directed field', componentName));
    semilogx(componentMultiplierAx, rows.hz, rows.command_multiplier, '-o', ...
        'Color', componentColors(componentIndex, :), ...
        'MarkerFaceColor', componentColors(componentIndex, :), ...
        'LineWidth', 1.2, 'MarkerSize', 4, ...
        'DisplayName', sprintf('%s-directed field', componentName));
end
yline(componentGainAx, 1.0, 'k:', 'Commanded = measured', 'HandleVisibility', 'off');
yline(componentMultiplierAx, 1.0, 'k:', 'No correction', 'HandleVisibility', 'off');
configureFrequencyAxes(componentGainAx, 'Measured Component Gain', ...
    'Measured / commanded component');
configureFrequencyAxes(componentMultiplierAx, 'Component Correction', ...
    'Required command multiplier');
legend(componentGainAx, 'Location', 'best', 'FontSize', 8);
legend(componentMultiplierAx, 'Location', 'best', 'FontSize', 8);
exportgraphics(componentFig, fullfile(outputDir, 'wideband_component_response.png'), ...
    'Resolution', 300);
exportgraphics(componentFig, fullfile(outputDir, 'wideband_component_response.pdf'), ...
    'ContentType', 'vector');
if ~keepFigures
    close(componentFig);
end

modelFig = figure( ...
    'Color', 'white', ...
    'Name', 'Wideband Compensation Multiplier', ...
    'Position', [80, 90, 1420, 480]);
modelLayout = tiledlayout(modelFig, 1, 3, ...
    'TileSpacing', 'compact', 'Padding', 'compact');
title(modelLayout, ...
    'Frequency-Dependent Dynamic Correction: B_{command} = M(f) B_{target}', ...
    'FontWeight', 'bold');
modelSummary = table();

for axisIndex = 1:numel(axesList)
    axisName = axesList(axisIndex);
    rows = sortrows(fits(fits.axis == axisName, :), 'hz');
    ax = nexttile(modelLayout);
    ax.Toolbar.Visible = 'off';
    hold(ax, 'on');
    title(ax, sprintf('Rotation about %s', axisName), 'FontWeight', 'bold');
    if isempty(rows)
        text(ax, 0.5, 0.5, 'No data', 'Units', 'normalized', ...
            'HorizontalAlignment', 'center');
        continue;
    end

    valid = isfinite(rows.hz) & isfinite(rows.command_multiplier) & ...
        rows.command_multiplier > 0;
    hz = rows.hz(valid);
    multiplier = rows.command_multiplier(valid);
    fitDegree = min(3, numel(hz) - 1);
    u = log10(hz);
    coefficients = polyfit(u, multiplier, fitDegree);
    predicted = polyval(coefficients, u);
    r2 = calculateR2(multiplier, predicted);
    rmsError = sqrt(mean((multiplier - predicted) .^ 2, 'omitnan'));
    padded = zeros(1, 4);
    padded((5 - numel(coefficients)):4) = coefficients;

    denseHz = logspace(log10(min(hz)), log10(max(hz)), 300);
    denseMultiplier = polyval(coefficients, log10(denseHz));
    semilogx(ax, hz, multiplier, 'o', ...
        'Color', [0.10, 0.42, 0.68], ...
        'MarkerFaceColor', [0.10, 0.42, 0.68], ...
        'DisplayName', 'Per-frequency fit');
    semilogx(ax, denseHz, denseMultiplier, '-', ...
        'Color', [0.82, 0.25, 0.12], ...
        'LineWidth', 1.8, ...
        'DisplayName', sprintf('Smooth fit, R^2 = %.3f', r2));
    yline(ax, 1.0, 'k:', 'No correction', 'HandleVisibility', 'off');
    configureFrequencyAxes(ax, sprintf('Rotation about %s', axisName), ...
        'Correction multiplier M(f)');
    legend(ax, 'Location', 'northwest', 'FontSize', 8);
    equationText = sprintf([ ...
        'u = log_{10}(f)\n' ...
        'M = %.3g u^3 %+.3g u^2 %+.3g u %+.3g\n' ...
        'R^2 = %.4f, RMS = %.3g'], ...
        padded(1), padded(2), padded(3), padded(4), r2, rmsError);
    text(ax, 0.04, 0.06, equationText, ...
        'Units', 'normalized', ...
        'VerticalAlignment', 'bottom', ...
        'FontSize', 8, ...
        'BackgroundColor', 'white', ...
        'Margin', 4);

    modelSummary = [modelSummary; table( ...
        axisName, fitDegree, padded(1), padded(2), padded(3), padded(4), ...
        r2, rmsError, ...
        'VariableNames', { ...
            'axis', 'polynomial_degree', 'p3', 'p2', 'p1', 'p0', ...
            'r_squared', 'rms_multiplier_error' ...
        })]; %#ok<AGROW>
end

writetable(modelSummary, fullfile(outputDir, 'wideband_frequency_model_matlab.csv'));
exportgraphics(modelFig, fullfile(outputDir, 'wideband_compensation_model.png'), ...
    'Resolution', 300);
exportgraphics(modelFig, fullfile(outputDir, 'wideband_compensation_model.pdf'), ...
    'ContentType', 'vector');
if ~keepFigures
    close(modelFig);
end

selectedFrequencies = [1, 100, 250, 300, 350, 400, 500];
for axisIndex = 1:numel(axesList)
    axisName = axesList(axisIndex);
    axisRows = dynamic(dynamic.axis == axisName, :);
    fitRows = fits(fits.axis == axisName, :);
    if isempty(axisRows)
        continue;
    end
    linearityFig = figure( ...
        'Color', 'white', ...
        'Name', sprintf('Linearity Axis %s', axisName), ...
        'Position', [90, 80, 1460, 650]);
    linearityLayout = tiledlayout(linearityFig, 2, 4, ...
        'TileSpacing', 'compact', 'Padding', 'compact');
    title(linearityLayout, sprintf([ ...
        'Dynamic Amplitude Linearity, Rotation about %s: ' ...
        'B_{measured} = G(f) B_{command}'], axisName), ...
        'FontWeight', 'bold');

    for freqIndex = 1:numel(selectedFrequencies)
        requestedHz = selectedFrequencies(freqIndex);
        [availableDistance, rowIndex] = min(abs(fitRows.hz - requestedHz));
        ax = nexttile(linearityLayout);
        ax.Toolbar.Visible = 'off';
        hold(ax, 'on');
        if isempty(rowIndex) || availableDistance > 1e-6
            text(ax, 0.5, 0.5, 'No data', 'Units', 'normalized', ...
                'HorizontalAlignment', 'center');
            title(ax, sprintf('%g Hz', requestedHz));
            continue;
        end
        hz = fitRows.hz(rowIndex);
        points = sortrows(axisRows(axisRows.hz_cmd == hz, :), 'amp_cmd_mT');
        slope = fitRows.gain_fit_mT_per_command_mT(rowIndex);
        plot(ax, points.amp_cmd_mT, points.plane_mag_median_mT, 'o', ...
            'Color', [0.08, 0.45, 0.70], ...
            'MarkerFaceColor', [0.08, 0.45, 0.70], ...
            'MarkerSize', 5);
        commandRange = linspace(0, max(points.amp_cmd_mT) * 1.04, 100);
        plot(ax, commandRange, slope .* commandRange, 'k-', 'LineWidth', 1.4);
        grid(ax, 'on');
        box(ax, 'on');
        xlabel(ax, 'Commanded (mT)');
        ylabel(ax, 'Measured (mT)');
        title(ax, sprintf('%g Hz', hz), 'FontWeight', 'bold');
        text(ax, 0.05, 0.93, sprintf('G = %.3f\nM = %.3f', ...
            slope, fitRows.command_multiplier(rowIndex)), ...
            'Units', 'normalized', 'VerticalAlignment', 'top', ...
            'BackgroundColor', 'white', 'Margin', 3, 'FontSize', 8);
    end
    summaryAx = nexttile(linearityLayout);
    summaryAx.Toolbar.Visible = 'off';
    axis(summaryAx, 'off');
    text(summaryAx, 0.02, 0.95, sprintf('Axis %s calibration rule', axisName), ...
        'Units', 'normalized', 'VerticalAlignment', 'top', ...
        'FontWeight', 'bold', 'FontSize', 11);
    text(summaryAx, 0.02, 0.78, sprintf([ ...
        'At each frequency:\n' ...
        'B_{measured} = G(f) B_{command}\n' ...
        'B_{command} = B_{target} / G(f)\n\n' ...
        'Curved point sets or large\n' ...
        'residuals indicate that a\n' ...
        'frequency-only correction\n' ...
        'is insufficient.']), ...
        'Units', 'normalized', 'VerticalAlignment', 'top', 'FontSize', 9);
    exportgraphics(linearityFig, ...
        fullfile(outputDir, sprintf('wideband_linearity_axis%s.png', axisName)), ...
        'Resolution', 300);
    if ~keepFigures
        close(linearityFig);
    end
end

fprintf('\nWideband response plotting complete.\n');
fprintf('Output plots: %s\n', outputDir);
disp(modelSummary);
end

function configureFrequencyAxes(ax, plotTitle, yLabel)
grid(ax, 'on');
box(ax, 'on');
xlabel(ax, 'Frequency (Hz)');
ylabel(ax, yLabel);
title(ax, plotTitle, 'FontWeight', 'bold');
xlim(ax, [1, 500]);
xticks(ax, [10, 50, 100, 200, 300, 500]);
end

function r2 = calculateR2(actual, predicted)
denominator = sum((actual - mean(actual, 'omitnan')) .^ 2, 'omitnan');
if denominator <= 0
    r2 = NaN;
else
    r2 = 1 - sum((actual - predicted) .^ 2, 'omitnan') / denominator;
end
end
