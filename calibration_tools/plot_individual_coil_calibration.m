function summary = plot_individual_coil_calibration(runDir)
% Plot the single-coil static-current calibration sweep and fitted factors.
%
% This reads analysis/individual_coil_trials.csv, which contains one
% baseline-corrected mean measurement per commanded current. The fit is
% constrained through zero to match analyze_calibration.py:
%
%   measured field (mT) = gain (mT/A) * commanded current (A)
%
% For X and Y, each paired coil should generate one half of the total
% requested axis field, so factor = 0.5 / gain. For Z, factor = 1 / gain.
%
% Usage:
%   plot_individual_coil_calibration( ...
%       "calibration_runs/calibration_20260525_133839")
%
% Outputs are written to runDir/analysis_matlab:
%   individual_coil_fit.png
%   individual_coil_fit.pdf
%   individual_coil_residuals.png
%   individual_coil_calibration_matlab.csv

if nargin < 1 || strlength(string(runDir)) == 0
    runDir = uigetdir(pwd, "Select single-coil calibration run folder");
    if isequal(runDir, 0)
        error("No run folder selected.");
    end
end

runDir = char(runDir);
trialPath = fullfile(runDir, "analysis", "individual_coil_trials.csv");
if ~isfile(trialPath)
    error([ ...
        'Could not find %s. Run analyze_calibration.py on this run ' ...
        'folder before generating the MATLAB plots.'], trialPath);
end

trials = readtable(trialPath, "TextType", "string");
requiredVariables = [ ...
    "coil_channel", "current_A", "primary_mT", "std_primary_mT" ...
];
if ~all(ismember(requiredVariables, string(trials.Properties.VariableNames)))
    error("The individual-coil trial CSV does not contain the expected columns.");
end

channels = ["xp", "xm", "yp", "ym", "z"];
plotLabels = ["xP (+X)", "xM (-X)", "yP (+Y)", "yM (-Y)", "Z (+Z)"];
expectedAxes = ["+X", "-X", "+Y", "-Y", "+Z"];
fieldShare = [0.5, 0.5, 0.5, 0.5, 1.0];
colors = [
    0.05, 0.45, 0.74;
    0.85, 0.33, 0.10;
    0.14, 0.62, 0.32;
    0.49, 0.18, 0.56;
    0.93, 0.69, 0.13
];

gain = nan(5, 1);
factor = nan(5, 1);
rmsResidual = nan(5, 1);
rSquaredOrigin = nan(5, 1);
numTrials = zeros(5, 1);
residuals = cell(5, 1);
currentValues = cell(5, 1);

maxField = max(abs(trials.primary_mT), [], "omitnan");
yLimit = ceil(1.08 * maxField);
if yLimit < 1
    yLimit = 1;
end

fitFig = figure( ...
    "Color", "white", ...
    "Name", "Individual-Coil Calibration Fits", ...
    "Position", [80, 80, 1320, 760]);
fitLayout = tiledlayout(fitFig, 2, 3, ...
    "TileSpacing", "compact", "Padding", "compact");
title(fitLayout, ...
    "Individual-Coil Static Calibration: Measured Fields and Linear Fits", ...
    "FontWeight", "bold");

for k = 1:numel(channels)
    channelRows = sortrows(trials(trials.coil_channel == channels(k), :), "current_A");
    if isempty(channelRows)
        warning("No measurements found for coil %s.", channels(k));
        continue;
    end

    current = channelRows.current_A;
    measuredField = channelRows.primary_mT;
    measurementStd = channelRows.std_primary_mT;
    slope = sum(current .* measuredField) / sum(current .^ 2);
    fitResiduals = measuredField - slope .* current;
    sse = sum(fitResiduals .^ 2);
    zeroReferencedTotal = sum(measuredField .^ 2);

    gain(k) = slope;
    factor(k) = fieldShare(k) / slope;
    rmsResidual(k) = sqrt(mean(fitResiduals .^ 2));
    rSquaredOrigin(k) = 1 - sse / zeroReferencedTotal;
    numTrials(k) = height(channelRows);
    residuals{k} = fitResiduals;
    currentValues{k} = current;

    ax = nexttile(fitLayout);
    ax.Toolbar.Visible = "off";
    hold(ax, "on");
    errorbar(ax, current, measuredField, measurementStd, "o", ...
        "Color", colors(k, :), ...
        "MarkerFaceColor", colors(k, :), ...
        "MarkerEdgeColor", "white", ...
        "LineStyle", "none", ...
        "LineWidth", 0.8, ...
        "MarkerSize", 5, ...
        "CapSize", 4, ...
        "DisplayName", "Measured mean +/- temporal SD");
    fitCurrent = linspace(min(current), max(current), 200);
    plot(ax, fitCurrent, slope .* fitCurrent, "-", ...
        "Color", [0.12, 0.12, 0.12], ...
        "LineWidth", 1.7, ...
        "DisplayName", "Origin-constrained fit");
    xline(ax, 0, ":", "Color", [0.55, 0.55, 0.55], "HandleVisibility", "off");
    yline(ax, 0, ":", "Color", [0.55, 0.55, 0.55], "HandleVisibility", "off");
    grid(ax, "on");
    box(ax, "on");
    xlim(ax, [-10.75, 10.75]);
    ylim(ax, [-yLimit, yLimit]);
    xticks(ax, -10:5:10);
    xlabel(ax, "Commanded current (A)");
    ylabel(ax, "Primary field (mT)");
    title(ax, plotLabels(k), "FontWeight", "bold");
    annotationText = sprintf([ ...
        'B = %.4f I\n' ...
        'factor = %.4f A/mT\n' ...
        'RMS = %.3f mT\n' ...
        'R^2_0 = %.5f'], ...
        gain(k), factor(k), rmsResidual(k), rSquaredOrigin(k));
    text(ax, 0.04, 0.95, annotationText, ...
        "Units", "normalized", ...
        "VerticalAlignment", "top", ...
        "FontSize", 9, ...
        "BackgroundColor", "white", ...
        "Margin", 4);
    if k == 1
        legend(ax, "Location", "southeast", "FontSize", 8);
    end
end

summary = table( ...
    channels(:), expectedAxes(:), numTrials, gain, 1 ./ gain, fieldShare(:), ...
    factor, rmsResidual, rSquaredOrigin, ...
    'VariableNames', { ...
        'coil_channel', 'expected_axis', 'num_trials', 'gain_mT_per_A_fit', ...
        'amps_per_mT_single_coil', 'field_share_in_paired_command', ...
        'recommended_firmware_factor', 'fit_rms_residual_mT', ...
        'r_squared_origin_constrained' ...
    });

summaryAx = nexttile(fitLayout);
summaryAx.Toolbar.Visible = "off";
axis(summaryAx, "off");
text(summaryAx, 0.02, 0.98, "Recommended firmware factors", ...
    "Units", "normalized", ...
    "VerticalAlignment", "top", ...
    "FontWeight", "bold", ...
    "FontSize", 12);
for k = 1:numel(channels)
    rowText = sprintf("%-3s   %.4f A/mT", channels(k), factor(k));
    text(summaryAx, 0.08, 0.86 - 0.10 * k, rowText, ...
        "Units", "normalized", ...
        "FontName", "Consolas", ...
        "FontSize", 11, ...
        "Color", colors(k, :));
end
methodText = sprintf([ ...
    'Fit constrained through zero:\n' ...
    'gain = sum(I .* B) / sum(I.^2)\n\n' ...
    'X/Y factor = 0.5 / gain\n' ...
    'Z factor = 1.0 / gain']);
text(summaryAx, 0.02, 0.23, methodText, ...
    "Units", "normalized", ...
    "VerticalAlignment", "top", ...
    "FontSize", 9);

outputDir = fullfile(runDir, "analysis_matlab");
if ~exist(outputDir, "dir")
    mkdir(outputDir);
end
writetable(summary, fullfile(outputDir, "individual_coil_calibration_matlab.csv"));
exportgraphics(fitFig, fullfile(outputDir, "individual_coil_fit.png"), "Resolution", 300);
exportgraphics(fitFig, fullfile(outputDir, "individual_coil_fit.pdf"), "ContentType", "vector");

residualFig = figure( ...
    "Color", "white", ...
    "Name", "Individual-Coil Calibration Residuals", ...
    "Position", [100, 100, 1120, 520]);
residualAx = axes(residualFig);
residualAx.Toolbar.Visible = "off";
hold(residualAx, "on");
for k = 1:numel(channels)
    if isempty(currentValues{k})
        continue;
    end
    plot(residualAx, currentValues{k}, residuals{k}, "o-", ...
        "Color", colors(k, :), ...
        "MarkerFaceColor", colors(k, :), ...
        "LineWidth", 1.0, ...
        "DisplayName", channels(k));
end
yline(residualAx, 0, "k:", "HandleVisibility", "off");
grid(residualAx, "on");
box(residualAx, "on");
xlim(residualAx, [-10.75, 10.75]);
xticks(residualAx, -10:2:10);
xlabel(residualAx, "Commanded current (A)");
ylabel(residualAx, "Measured field - fitted field (mT)");
title(residualAx, "Residuals From Origin-Constrained Calibration Fits", ...
    "FontWeight", "bold");
legend(residualAx, "Location", "eastoutside");
exportgraphics(residualFig, fullfile(outputDir, "individual_coil_residuals.png"), ...
    "Resolution", 300);

fprintf("\nIndividual-coil calibration plot complete.\n");
fprintf("Input points: %s\n", trialPath);
fprintf("Output plots: %s\n", outputDir);
disp(summary(:, { ...
    'coil_channel', 'gain_mT_per_A_fit', 'recommended_firmware_factor', ...
    'fit_rms_residual_mT', 'r_squared_origin_constrained' ...
}));
end
