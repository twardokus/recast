% Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

% Plot critical conflict exposure by mined scenario.
%
% Usage from the repository root:
%   run('tools/matlab/plot_critical_conflict_exposure.m')
%
% Optional:
%   Set analysisDir before running to point at another generated analysis folder.

scriptDir = fileparts(mfilename('fullpath'));
repoRoot = fullfile(scriptDir, '..', '..');

if ~exist('analysisDir', 'var')
    analysisDir = fullfile(repoRoot, 'results', 'mined-conflict-set-broad', ...
        'aggregate-analysis-no-jamming');
end

dataPath = fullfile(analysisDir, 'critical_exposure_plot_data.csv');
metaPath = fullfile(analysisDir, 'scenario_metadata.csv');

T = readtable(dataPath, 'TextType', 'string');
metaOpts = detectImportOptions(metaPath, 'TextType', 'string');
metaOpts = setvartype(metaOpts, metaOpts.VariableNames, 'string');
M = readtable(metaPath, metaOpts);

scenarioLabels = categorical(T.scenario);
scenarioLabels = reordercats(scenarioLabels, cellstr(T.scenario));

series = [T.replay_critical_exposure_s, T.responsive_critical_exposure_s];

figure('Color', 'w', 'Position', [100 100 1100 520]);
b = bar(scenarioLabels, series, 'grouped');
b(1).FaceColor = [0.85 0.37 0.12];
b(2).FaceColor = [0.10 0.62 0.47];

ylabel('Critical conflict exposure (s)');
xlabel('Mined conflict scenario');
title('Critical Conflict Exposure by Scenario');
legend({'Non-responsive replay', 'RECAST responsive'}, ...
    'Location', 'northoutside', 'Orientation', 'horizontal');
grid on;
box off;
set(gca, 'FontName', 'Arial', 'FontSize', 11);

subtitle('Critical conflict: TCA <= 4 s and DCA <= 8 m');

% Mark scenarios where RECAST does not reduce critical exposure.
hold on;
improvement = T.replay_critical_exposure_s - T.responsive_critical_exposure_s;
failureIdx = find(improvement <= 0);
if ~isempty(failureIdx)
    yMax = max(series, [], 'all', 'omitnan');
    scatter(failureIdx, repmat(yMax * 1.05, numel(failureIdx), 1), ...
        45, 'x', 'MarkerEdgeColor', [0.75 0.10 0.10], 'LineWidth', 1.6);
    text(failureIdx, repmat(yMax * 1.09, numel(failureIdx), 1), ...
        "no gain", 'HorizontalAlignment', 'center', ...
        'FontSize', 8, 'Color', [0.75 0.10 0.10]);
    ylim([0, yMax * 1.18]);
end
hold off;

fprintf('Loaded %d scenarios from %s\n', height(T), dataPath);
fprintf('Scenario metadata loaded from %s\n', metaPath);
fprintf('Mean exposure reduction: %.3f s\n', mean(improvement, 'omitnan'));
fprintf('Failure/non-improvement cases: %d / %d\n', numel(failureIdx), height(T));

outPng = fullfile(analysisDir, 'critical_exposure_by_scenario_matlab.png');
outPdf = fullfile(analysisDir, 'critical_exposure_by_scenario_matlab.pdf');
exportgraphics(gcf, outPng, 'Resolution', 300);
exportgraphics(gcf, outPdf, 'ContentType', 'vector');
fprintf('Wrote %s\n', outPng);
fprintf('Wrote %s\n', outPdf);

% Show a compact scenario metadata table in the console.
disp(M(:, {'scenario', 'candidate_index', 'background_vehicles', ...
    'depart_a_s', 'depart_b_s', 'movement_a_from_edge', ...
    'movement_a_to_edge', 'movement_b_from_edge', 'movement_b_to_edge'}));
