%% EVALUATE_TESTS Metrics and figures for the Segway test runs.
% Reads every run_<id>_<kind>.csv in dataDir (the per-run CSVs the server's
% test runner saves, "samples CSV" on the website), then
%   - prints a table per test kind and writes all metrics to summary.csv,
%   - saves a time-series figure per run (run_<id>_<kind>.pdf/.png),
%   - saves comparison figures of the stand-still runs (stand_still_*.pdf/.png).
% What each metric means is in run_metrics.m.
%
% dataDir can also be the server's segway_tests/ folder: its results.jsonl
% then gives the commanded distance or angle. Otherwise, put it in the
% "commanded" column of notes.csv. That file's "note" column is added to
% the figure titles (e.g. what was changed on the robot before the run).

clear;
close all;

%% Settings
here = fileparts(mfilename('fullpath'));
if isempty(here)
    here = pwd;
end
dataDir = fullfile(here, 'data');
figDir = fullfile(here, 'figures');
% Stand-still runs to compare: [] = every one at least minCompareS long
compareIds = [];
minCompareS = 20;
makeRunFigures = true;
% Drive figures for the report: two example runs side by side, and the
% ToF-off runs whose dead reckoning the ToF can check ([] = skip a figure)
driveExampleIds = [42 46];
deadReckoningIds = [38 39 40 41 42];

%% Load and evaluate
files = dir(fullfile(dataDir, 'run_*.csv'));
files = files(~cellfun(@isempty, regexp({files.name}, '^run_\d+_[a-z_]+\.csv$')));
if isempty(files)
    error('No run_<id>_<kind>.csv files in %s', dataDir);
end
notes = table();
notesFile = fullfile(dataDir, 'notes.csv');
if isfile(notesFile)
    notes = readtable(notesFile, 'TextType', 'string', 'Delimiter', ',');
end

runs = cell(numel(files), 1);
ms = cell(numel(files), 1);
for k = 1:numel(files)
    runs{k} = load_run(fullfile(files(k).folder, files(k).name), notes);
    ms{k} = run_metrics(runs{k});
end
[~, order] = sort(cellfun(@(r) r.id, runs));
runs = runs(order);
ms = ms(order);
summary = struct2table([ms{:}]);

if ~isfolder(figDir)
    mkdir(figDir);
end
writetable(summary, fullfile(figDir, 'summary.csv'));

%% Print
fmt = @(tbl) varfun(@(x) round(x, 3), tbl, 'InputVariables', ...
    @(x) isnumeric(x) && ~islogical(x), 'OutputFormat', 'table');
show = {
    "stand_still", ["pitch_std_deg" "pitch_offset_deg" "pos_std_mm" "pos_range_mm" ...
        "pos_drift_mm" "kf_drift_mm" "est_err_std_mm" "kf_ref_offset_mm" ...
        "sway_period_s" "sway_amp_mm" "yaw_drift_deg" "duty_rms"]
    "drive", ["commanded" "move_time_s" "ref_travel_m" "kf_travel_m" "tof_travel_m" ...
        "kf_error_m" "tof_error_m" "overshoot_m" "yaw_deg" "pitch_std_deg" "balancing_pct"]
    "turn", ["commanded" "move_time_s" "yaw_deg" "yaw_error_deg" "overshoot_deg" ...
        "kf_travel_m" "pitch_std_deg" "balancing_pct"]
    };
for s = 1:size(show, 1)
    rows = summary.kind == show{s, 1};
    if ~any(rows)
        continue
    end
    numbers = fmt(summary(rows, show{s, 2}));
    numbers.Properties.VariableNames = show{s, 2};
    fprintf('\n=== %s ===\n', strrep(show{s, 1}, '_', ' '));
    disp([summary(rows, ["id" "use_tof" "note"]) numbers]);
end
fprintf('Metrics of every run: %s\n', fullfile(figDir, 'summary.csv'));

%% Figures per run
if makeRunFigures
    for k = 1:numel(runs)
        fig = plot_run(runs{k}, ms{k});
        save_figure(fig, figDir, runs{k}.name);
    end
end

%% Stand-still comparison
still = cellfun(@(r, m) r.kind == "stand_still" && m.duration_s >= minCompareS, runs, ms);
if ~isempty(compareIds)
    still = ismember(cellfun(@(r) r.id, runs), compareIds);
end
if any(still)
    figs = plot_comparison(runs(still), ms(still));
    for name = string(fieldnames(figs))'
        save_figure(figs.(name), figDir, "stand_still_" + name);
    end
end
%% Drive comparison
drive = cellfun(@(r) r.kind == "drive", runs);
if any(drive)
    cols = ["id" "use_tof" "commanded" "cmd_speed_mps" "move_time_s" ...
        "ref_travel_m" "kf_travel_m" "tof_travel_m" "kf_error_m" "tof_error_m" ...
        "overshoot_m" "ref_lead_max_m" "end_speed_mps" "pre_pitch_std_deg" ...
        "pre_kf_std_mm" "pre_tof_std_mm" "pre_tof_n" "pitch_std_deg" ...
        "pitch_max_deg" "est_err_std_mm" "tof_valid_pct" "balancing_pct"];
    writetable(summary(summary.kind == "drive", cols), fullfile(figDir, 'drive_summary.csv'));
    save_figure(plot_still_sway(runs(drive), ms(drive)), figDir, "drive_still_sway");
    ids = cellfun(@(r) r.id, runs);
    pick = @(want) arrayfun(@(i) find(ids == i, 1), want(ismember(want, ids)));
    if ~isempty(driveExampleIds)
        e = pick(driveExampleIds);
        save_figure(plot_drive_examples(runs(e), ms(e)), figDir, "drive_examples");
    end
    if ~isempty(deadReckoningIds)
        d = pick(deadReckoningIds);
        save_figure(plot_deadreckoning(runs(d)), figDir, "drive_deadreckoning");
    end
end
%% Report figures and tables: stand still and turns
if any(still)
    keep = ["id" "use_tof" "duration_s" "pitch_std_deg" "pitch_max_deg" "pos_std_mm" ...
        "pos_range_mm" "pos_drift_mm" "kf_std_mm" "kf_drift_mm" "est_err_std_mm" ...
        "sway_period_s" "sway_amp_mm" "yaw_std_deg" "yaw_drift_deg" "duty_rms" ...
        "tof_valid_pct" "balancing_pct"];
    writetable(summary(ismember(summary.id, cellfun(@(r) r.id, runs(still))), keep), ...
        fullfile(figDir, 'still_summary.csv'));
    % The position comparison without its overall title: the caption says it
    tl = findobj(figs.position, 'Type', 'tiledlayout');
    title(tl, '');
    subtitle(tl, '');
    save_figure(figs.position, figDir, "still_position");
end
turn = cellfun(@(r) r.kind == "turn", runs);
if any(turn)
    keep = ["id" "use_tof" "commanded" "move_time_s" "yaw_deg" "yaw_error_deg" ...
        "overshoot_deg" "kf_travel_m" "pos_dev_max_m" "fell_after_s" "pitch_std_deg" ...
        "pitch_max_deg" "pre_pitch_std_deg" "pre_kf_std_mm" "end_speed_mps" ...
        "tof_valid_pct" "balancing_pct"];
    writetable(summary(summary.kind == "turn", keep), fullfile(figDir, 'turn_summary.csv'));
    save_figure(plot_turns(runs(turn), ms(turn)), figDir, "turns");
end
fprintf('Figures: %s\n', figDir);
