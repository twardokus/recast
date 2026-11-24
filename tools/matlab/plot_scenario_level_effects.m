% Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

% Plot scenario-level RECAST effects with 95% bootstrap confidence intervals.
%
% Usage from the repository root:
%   run('tools/matlab/plot_scenario_level_effects.m')
%
% Optional:
%   Set analysisDir before running to point at another generated analysis folder.

scriptDir = fileparts(mfilename('fullpath'));
repoRoot = fullfile(scriptDir, '..', '..');

if ~exist('analysisDir', 'var')
    analysisDir = fullfile(repoRoot, 'results', 'mined-conflict-set-broad', ...
        'aggregate-analysis-no-jamming');
end

effectsPath = fullfile(analysisDir, 'scenario_effects_plot_data.csv');
summaryPath = fullfile(analysisDir, 'scenario_effect_summary.csv');

E = readtable(effectsPath, 'TextType', 'string');
S = readtable(summaryPath, 'TextType', 'string');

metricKeys = ["critical_exposure_reduction_s", "min_dca_improvement_m"];
metricLabels = ["Critical exposure reduction", "Minimum DCA improvement"];
metricUnits = ["s", "m"];
metricColors = [
    0.10 0.62 0.47
    0.22 0.49 0.72
];

values = {
    E.critical_exposure_reduction_s
    E.min_dca_improvement_m
};
failureValues = {
    E.critical_exposure_failure
    E.min_dca_failure
};

allValues = [values{1}; values{2}];
yMin = min([0; allValues], [], 'omitnan');
yMax = max([1; allValues], [], 'omitnan');
yPad = max(0.5, 0.16 * (yMax - yMin));
yLim = [yMin - yPad, yMax + yPad];
if yLim(1) > 0
    yLim(1) = 0;
end

figure('Color', 'w', 'Position', [100 100 930 520]);
hold on;
grid on;
box off;

yline(0, '--', 'No improvement', ...
    'Color', [0.25 0.25 0.25], ...
    'LabelHorizontalAlignment', 'right', ...
    'LabelVerticalAlignment', 'bottom');

rng(7);
for i = 1:numel(metricKeys)
    xCenter = i;
    y = values{i};
    failures = parseLogicalColumn(failureValues{i});
    jitter = (rand(size(y)) - 0.5) * 0.20;

    scatter(xCenter + jitter(~failures), y(~failures), 42, ...
        metricColors(i, :), 'filled', ...
        'MarkerFaceAlpha', 0.68, 'MarkerEdgeAlpha', 0.68);
    scatter(xCenter + jitter(failures), y(failures), 42, ...
        [0.78 0.16 0.16], 'filled', ...
        'MarkerFaceAlpha', 0.78, 'MarkerEdgeAlpha', 0.78);

    row = S(S.metric == metricKeys(i), :);
    mu = row.mean;
    ciLow = row.ci95_low;
    ciHigh = row.ci95_high;

    plot([xCenter xCenter], [ciLow ciHigh], ...
        'Color', [0.07 0.07 0.07], 'LineWidth', 2.0);
    plot([xCenter - 0.08 xCenter + 0.08], [ciLow ciLow], ...
        'Color', [0.07 0.07 0.07], 'LineWidth', 2.0);
    plot([xCenter - 0.08 xCenter + 0.08], [ciHigh ciHigh], ...
        'Color', [0.07 0.07 0.07], 'LineWidth', 2.0);
    plot([xCenter - 0.13 xCenter + 0.13], [mu mu], ...
        'Color', [0.02 0.02 0.02], 'LineWidth', 6.0);

    text(xCenter, ciHigh + 0.04 * range(yLim), ...
        sprintf('mean %.2f %s', mu, metricUnits(i)), ...
        'HorizontalAlignment', 'center', ...
        'FontSize', 10, 'FontName', 'Arial');
    text(xCenter, yLim(1) + 0.05 * range(yLim), ...
        sprintf('failures %d/%d', row.failure_count, row.n), ...
        'HorizontalAlignment', 'center', ...
        'FontSize', 10, 'FontName', 'Arial', ...
        'Color', [0.35 0.35 0.35]);
end

hold off;
ylim(yLim);
xlim([0.45, numel(metricKeys) + 0.55]);
xticks(1:numel(metricKeys));
xticklabels(metricLabels);
ylabel('RECAST effect vs non-responsive replay');
title('Scenario-Level Effects with 95% Bootstrap CI');
subtitle('Positive values indicate improved safety relative to the baseline');
set(gca, 'FontName', 'Arial', 'FontSize', 11);

fprintf('Loaded %d scenario effects from %s\n', height(E), effectsPath);
for i = 1:height(S)
    fprintf('%s: mean %.3f %s, 95%% CI [%.3f, %.3f], failures %d/%d\n', ...
        S.label(i), S.mean(i), S.unit(i), S.ci95_low(i), S.ci95_high(i), ...
        S.failure_count(i), S.n(i));
end

outPng = fullfile(analysisDir, 'scenario_level_effects_matlab.png');
outPdf = fullfile(analysisDir, 'scenario_level_effects_matlab.pdf');
exportgraphics(gcf, outPng, 'Resolution', 300);
exportgraphics(gcf, outPdf, 'ContentType', 'vector');
fprintf('Wrote %s\n', outPng);
fprintf('Wrote %s\n', outPdf);

function out = parseLogicalColumn(values)
    if islogical(values)
        out = values;
    elseif isnumeric(values)
        out = values ~= 0;
    else
        out = lower(string(values)) == "true" | string(values) == "1";
    end
end
