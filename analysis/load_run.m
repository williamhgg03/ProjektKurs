function run = load_run(file, notes)
%LOAD_RUN Read one test run saved by the server (run_<id>_<kind>.csv).
%   run = LOAD_RUN(file) returns a struct with
%     T        every telemetry sample (a table with the CSV's columns)
%     bal      true for the samples where the robot was balancing
%     tof      each valid ToF measurement once: time t (s), wall distance x (m),
%              and pos (m), the robot position it implies in the Kalman
%              filter's frame (see below)
%     id, kind, use_tof, spec, note, label
%
%   run = LOAD_RUN(file, notes) takes the note and, if the server's
%   results.jsonl is not next to the file, the commanded distance (m) or
%   angle (deg) from a table with the columns id, note and commanded
%   (data/notes.csv).
%
%   ToF position: tof_x_m is a distance to the wall, so it changes by +dx or
%   -dx when the robot moves dx, depending on which way the sensor faces.
%   The sign is taken from whichever of kf_x -/+ tof_x varies least, and the
%   offset puts the ToF position on the Kalman estimate over the first second
%   the robot balanced. So tof.pos - kf_x is the estimator's error, and
%   tof.pos is the ground truth whether or not the controller used the ToF.

arguments
    file (1,1) string
    notes table = table()
end

[folder, name] = fileparts(file);
tok = regexp(name, 'run_(\d+)_([a-z_]+)$', 'tokens', 'once');
if isempty(tok)
    error('load_run:name', '%s is not named run_<id>_<kind>.csv', name);
end

opts = detectImportOptions(file, 'Delimiter', ',', 'TextType', 'string');
names = string(opts.VariableNames);
textCols = intersect(["phase" "mode" "tof_result"], names);
opts = setvartype(opts, setdiff(names, textCols), 'double');
opts = setvartype(opts, textCols, 'string');
T = readtable(file, opts);

run.file = file;
run.name = string(name);
run.id = str2double(tok{1});
run.kind = string(tok{2});
run.T = T;
run.bal = T.mode == "balancing";
run.use_tof = mean(T.use_tof, 'omitnan') >= 0.5;

% Each ToF measurement once: a sample repeats the latest one until a new one
% arrives. Its time is when the sensor measured, not when it was sent.
isNew = [true; diff(T.tof_t_us) ~= 0] & T.tof_t_us > 0;
valid = isNew & T.tof_result == "valid" & ~isnan(T.tof_x_m);
usPerS = 1e6;
t0us = T.t_us(1) - T.t_s(1) * usPerS;
tof = table((T.tof_t_us(valid) - t0us) / usPerS, T.tof_x_m(valid), ...
    T.tof_sigma_mm(valid), 'VariableNames', {'t', 'x', 'sigma_mm'});
[~, keep] = unique(tof.t);
tof = tof(keep, :);
run.tof_measured = nnz(isNew);

% Only where the robot balanced: the estimate means nothing otherwise
tb = T.t_s(run.bal);
kfAt = interp1(tb, T.kf_x_m(run.bal), tof.t, 'linear', NaN);
ok = ~isnan(kfAt);
run.tof_sign = 1;
tof.pos = nan(height(tof), 1);
if nnz(ok) >= 10
    if std(kfAt(ok) + tof.x(ok)) < std(kfAt(ok) - tof.x(ok))
        run.tof_sign = -1;
    end
    first = ok & tof.t <= tof.t(find(ok, 1)) + 1;
    offset = median(kfAt(first) - run.tof_sign * tof.x(first));
    tof.pos = run.tof_sign * tof.x + offset;
end
run.tof = tof;

% What was commanded: the server's results.jsonl, else the notes
run.spec = struct();
index = fullfile(folder, 'results.jsonl');
if isfile(index)
    for line = readlines(index)'
        if strlength(strtrim(line)) == 0
            continue
        end
        r = jsondecode(line);
        if r.id == run.id
            run.spec = r.spec;
        end
    end
end
run.note = "";
run.commanded = commanded_from(run.spec);
if ~isempty(notes) && ismember('id', notes.Properties.VariableNames)
    row = find(notes.id == run.id, 1);
    if ~isempty(row)
        if ismember('note', notes.Properties.VariableNames)
            run.note = string(notes.note(row));
            if ismissing(run.note)
                run.note = "";
            end
        end
        if isnan(run.commanded) && ismember('commanded', notes.Properties.VariableNames)
            run.commanded = double(notes.commanded(row));
        end
    end
end

onOff = ["off" "on"];
run.label = sprintf('Run %03d · %s · ToF %s', run.id, ...
    strrep(run.kind, '_', ' '), onOff(run.use_tof + 1));
if strlength(run.note) > 0
    run.label = run.label + " · " + run.note;
end
run.label = string(run.label);
end

function c = commanded_from(spec)
c = NaN;
if isfield(spec, 'distance_m')
    c = spec.distance_m;
elseif isfield(spec, 'angle_deg')
    c = spec.angle_deg;
end
end
