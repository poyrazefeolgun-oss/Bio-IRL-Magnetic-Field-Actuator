function analyze_calibration_matlab(runDir)
% Analyze data produced by calibration_sequence.py.
%
% Usage:
%   analyze_calibration_matlab("calibration_runs/calibration_20260523_120000")
%
% Outputs are written to runDir/analysis_matlab:
%   static_summary_matlab.csv
%   dynamic_summary_matlab.csv
%   hardware_limits_matlab.csv

if nargin < 1 || strlength(string(runDir)) == 0
    runDir = uigetdir(pwd, "Select calibration run folder");
    if isequal(runDir, 0)
        error("No run folder selected.");
    end
end

runDir = char(runDir);
manifestPath = fullfile(runDir, "trial_manifest.csv");
manifest = readtable(manifestPath, "TextType", "string");
analysisDir = fullfile(runDir, "analysis_matlab");
if ~exist(analysisDir, "dir")
    mkdir(analysisDir);
end

baseline = computeBaseline(runDir, manifest);

staticRows = table();
dynamicRows = table();

for i = 1:height(manifest)
    row = manifest(i, :);
    mode = string(row.mode);
    if mode == "static"
        staticRows = [staticRows; analyzeStaticTrial(runDir, row, baseline)]; %#ok<AGROW>
    elseif mode == "dynamic"
        dynamicRows = [dynamicRows; analyzeDynamicTrial(runDir, row, baseline)]; %#ok<AGROW>
    end
end

if height(staticRows) > 0
    writetable(staticRows, fullfile(analysisDir, "static_summary_matlab.csv"));
end
if height(dynamicRows) > 0
    writetable(dynamicRows, fullfile(analysisDir, "dynamic_summary_matlab.csv"));
    limits = computeHardwareLimits(dynamicRows);
    writetable(limits, fullfile(analysisDir, "hardware_limits_matlab.csv"));
else
    limits = table();
end

fprintf("\nCalibration analysis complete.\n");
fprintf("Baseline offset [X Y Z] mT = [%.4f %.4f %.4f]\n", baseline(1), baseline(2), baseline(3));
if height(staticRows) > 0
    fprintf("Static summary: %s\n", fullfile(analysisDir, "static_summary_matlab.csv"));
end
if height(dynamicRows) > 0
    fprintf("Dynamic summary: %s\n", fullfile(analysisDir, "dynamic_summary_matlab.csv"));
    fprintf("Hardware limits: %s\n", fullfile(analysisDir, "hardware_limits_matlab.csv"));
    disp(limits);
end
end

function baseline = computeBaseline(runDir, manifest)
baseline = [0, 0, 0];
idx = find(string(manifest.mode) == "baseline", 1, "first");
if isempty(idx)
    return;
end
data = readTrial(runDir, manifest.file(idx));
data = trimEdges(data, 0.05);
baseline = [
    mean(data.CoilX_mT, "omitnan"), ...
    mean(data.CoilY_mT, "omitnan"), ...
    mean(data.CoilZ_mT, "omitnan")
];
end

function data = readTrial(runDir, relFile)
data = readtable(fullfile(runDir, char(relFile)), "TextType", "string");
end

function dataOut = trimEdges(data, frac)
n = height(data);
trimN = floor(n * frac);
if n - 2 * trimN < 10
    dataOut = data;
else
    dataOut = data((trimN + 1):(n - trimN), :);
end
end

function out = analyzeStaticTrial(runDir, row, baseline)
data = trimEdges(readTrial(runDir, row.file), 0.05);
B = [
    data.CoilX_mT - baseline(1), ...
    data.CoilY_mT - baseline(2), ...
    data.CoilZ_mT - baseline(3)
];
axisVec = normalizeVec([num(row.axis_x), num(row.axis_y), num(row.axis_z)]);
amp = num(row.amp_mT);
meanVec = mean(B, 1, "omitnan");
primary = dot(meanVec, axisVec);
crossVec = meanVec - primary * axisVec;
mag = sqrt(sum(B.^2, 2));
factorName = factorForAxis(string(row.axis_label));
currentFactor = currentFactorValue(row, factorName);
if amp > 0 && primary > 0.05 * amp && ~isnan(currentFactor)
    suggestedFactor = currentFactor * amp / primary;
else
    suggestedFactor = NaN;
end

out = table( ...
    string(row.trial_id), string(row.axis_label), amp, ...
    meanVec(1), meanVec(2), meanVec(3), primary, mean(mag, "omitnan"), ...
    primary / amp, norm(crossVec), 100 * norm(crossVec) / amp, ...
    string(factorName), currentFactor, suggestedFactor, height(data), ...
    'VariableNames', { ...
        'trial_id','axis','amp_cmd_mT','mean_x_mT','mean_y_mT','mean_z_mT', ...
        'primary_mT','mean_mag_mT','gain_primary','cross_axis_mT', ...
        'cross_axis_pct','factor_name','current_factor','suggested_factor','samples' ...
    } ...
);
end

function out = analyzeDynamicTrial(runDir, row, baseline)
data = trimEdges(readTrial(runDir, row.file), 0.05);
t = data.t_s - data.t_s(1);
B = [
    data.CoilX_mT - baseline(1), ...
    data.CoilY_mT - baseline(2), ...
    data.CoilZ_mT - baseline(3)
];
axisVec = [num(row.axis_x), num(row.axis_y), num(row.axis_z)];
[nAxis, uAxis, vAxis] = basisFromAxis(axisVec);
uComp = B * uAxis(:);
vComp = B * vAxis(:);
axisComp = B * nAxis(:);
planeMag = sqrt(uComp.^2 + vComp.^2);
totalMag = sqrt(sum(B.^2, 2));

phase = unwrap(atan2(vComp, uComp));
if numel(t) >= 2
    p = polyfit(t, phase, 1);
    angleFreq = abs(p(1)) / (2 * pi);
    sampleRate = (numel(t) - 1) / (t(end) - t(1));
else
    angleFreq = NaN;
    sampleRate = NaN;
end

if std(uComp, "omitnan") >= std(vComp, "omitnan")
    zeroFreq = zeroCrossFrequency(t, uComp);
else
    zeroFreq = zeroCrossFrequency(t, vComp);
end
actualFreq = angleFreq;
if isnan(actualFreq) || actualFreq <= 0
    actualFreq = zeroFreq;
end

amp = num(row.amp_mT);
hz = num(row.hz);
gainMedian = median(planeMag, "omitnan") / amp;
freqRatio = actualFreq / hz;

out = table( ...
    string(row.trial_id), string(row.waveform), string(row.axis_label), amp, hz, ...
    actualFreq, angleFreq, zeroFreq, freqRatio, 100 * (freqRatio - 1), ...
    mean(planeMag, "omitnan"), median(planeMag, "omitnan"), prctile(planeMag, 95), ...
    max(planeMag), max(totalMag), gainMedian, ...
    0.5 * (prctile(uComp, 99) - prctile(uComp, 1)), ...
    0.5 * (prctile(vComp, 99) - prctile(vComp, 1)), ...
    sqrt(mean(axisComp.^2, "omitnan")), sampleRate, height(data), ...
    'VariableNames', { ...
        'trial_id','waveform','axis','amp_cmd_mT','hz_cmd','actual_freq_hz', ...
        'angle_freq_hz','zero_cross_freq_hz','freq_ratio','freq_error_pct', ...
        'plane_mag_mean_mT','plane_mag_median_mT','plane_mag_p95_mT', ...
        'plane_mag_max_mT','total_mag_max_mT','gain_median','u_amp_pk_mT', ...
        'v_amp_pk_mT','axis_leakage_rms_mT','sample_rate_hz','samples' ...
    } ...
);
end

function limits = computeHardwareLimits(dynamicRows)
groups = unique(dynamicRows(:, {'waveform','axis','amp_cmd_mT'}));
limits = table();
for i = 1:height(groups)
    mask = dynamicRows.waveform == groups.waveform(i) & ...
           dynamicRows.axis == groups.axis(i) & ...
           dynamicRows.amp_cmd_mT == groups.amp_cmd_mT(i);
    rows = sortrows(dynamicRows(mask, :), "hz_cmd");
    gain90 = maxOrNaN(rows.hz_cmd(rows.gain_median >= 0.9));
    gain70 = maxOrNaN(rows.hz_cmd(rows.gain_median >= 0.7));
    freq5 = maxOrNaN(rows.hz_cmd(abs(rows.freq_error_pct) <= 5));
    limits = [limits; table(groups.waveform(i), groups.axis(i), groups.amp_cmd_mT(i), gain90, gain70, freq5, ...
        'VariableNames', {'waveform','axis','amp_cmd_mT','max_hz_gain_ge_0p9','max_hz_gain_ge_0p7','max_hz_freq_error_le_5pct'})]; %#ok<AGROW>
end
end

function value = maxOrNaN(values)
if isempty(values)
    value = NaN;
else
    value = max(values, [], "omitnan");
end
end

function x = num(v)
if isnumeric(v)
    x = double(v(1));
else
    x = str2double(string(v(1)));
end
end

function v = normalizeVec(v)
n = norm(v);
if n < 1e-12
    v = [0, 0, 0];
else
    v = v ./ n;
end
end

function [nAxis, uAxis, vAxis] = basisFromAxis(axisVec)
nAxis = normalizeVec(axisVec);
if abs(nAxis(1)) < 0.9
    helper = [1, 0, 0];
else
    helper = [0, 0, 1];
end
uAxis = normalizeVec(cross(nAxis, helper));
if norm(uAxis) < 1e-12
    uAxis = [1, 0, 0];
end
vAxis = cross(nAxis, uAxis);
end

function f = zeroCrossFrequency(t, y)
y = y - mean(y, "omitnan");
crossings = [];
for i = 2:numel(y)
    if y(i - 1) < 0 && y(i) >= 0
        dy = y(i) - y(i - 1);
        if abs(dy) < 1e-12
            frac = 0;
        else
            frac = -y(i - 1) / dy;
        end
        crossings(end + 1) = t(i - 1) + frac * (t(i) - t(i - 1)); %#ok<AGROW>
    end
end
if numel(crossings) < 2
    f = NaN;
else
    f = 1 / mean(diff(crossings), "omitnan");
end
end

function name = factorForAxis(axisLabel)
switch string(axisLabel)
    case "+X"
        name = "xP";
    case "-X"
        name = "xM";
    case "+Y"
        name = "yP";
    case "-Y"
        name = "yM";
    case {"+Z", "-Z"}
        name = "z";
    otherwise
        name = "";
end
end

function value = currentFactorValue(row, factorName)
switch string(factorName)
    case "xP"
        value = num(row.cal_xP);
    case "xM"
        value = num(row.cal_xM);
    case "yP"
        value = num(row.cal_yP);
    case "yM"
        value = num(row.cal_yM);
    case "z"
        value = num(row.cal_z);
    otherwise
        value = NaN;
end
end
