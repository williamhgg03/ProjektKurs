function fig = plot_drive_examples(runs, ms)
%PLOT_DRIVE_EXAMPLES Drive runs side by side: position and pitch over time.
%   fig = PLOT_DRIVE_EXAMPLES(runs, ms) takes a cell array of LOAD_RUN structs
%   of drive runs and their RUN_METRICS, one column per run. Top: position
%   reference, Kalman estimate and ToF-measured position, from where the robot
%   stood before the move, with the commanded distance dashed. Bottom: pitch
%   minus target. Time is from the start of the move; grey is the move phase.

c = plot_colors();
n = numel(runs);
fig = figure('Color', 'w', 'Units', 'centimeters', 'Position', [2 2 16 9], ...
    'Name', 'Drive examples');
tl = tiledlayout(fig, 2, n, 'TileSpacing', 'compact', 'Padding', 'compact');
onOff = ["off" "on"];
posAx = gobjects(1, n);
pitchAx = gobjects(1, n);
range = [0 0];
for k = 1:n
    r = runs{k};
    m = ms{k};
    T = r.T;
    b = r.bal;
    t = T.t_s;
    moveStart = t(find(T.phase == "move", 1));
    moveEnd = t(find(T.phase == "settle", 1));
    pre = find(T.phase == "pre" & b);
    startIdx = pre(t(pre) >= t(pre(end)) - 1);
    x0 = mean(T.kf_x_m(startIdx), 'omitnan');
    tt = t - moveStart;

    ax = nexttile(tl, k);
    posAx(k) = ax;
    hold(ax, 'on');
    shade(ax, 0, moveEnd - moveStart, c.move);
    plot(ax, tt(b), T.ref_x_m(b) - x0, '-', 'Color', c.ref, 'LineWidth', 1);
    plot(ax, tt(b), T.kf_x_m(b) - x0, '-', 'Color', c.kf, 'LineWidth', 1.2);
    ok = ~isnan(r.tof.pos);
    plot(ax, r.tof.t(ok) - moveStart, r.tof.pos(ok) - x0, '.', 'Color', c.tof, ...
        'MarkerSize', 5);
    shown = [T.ref_x_m(b); T.kf_x_m(b); r.tof.pos(ok)] - x0;
    range = [min([range(1); shown]) max([range(2); shown])];
    yline(ax, m.commanded, '--', 'Color', [0.4 0.4 0.4]);
    grid(ax, 'on');
    box(ax, 'on');
    title(ax, sprintf('Run %03d, ToF %s: %+.1f m at %.1f m/s', r.id, ...
        onOff(r.use_tof + 1), m.commanded, abs(m.cmd_speed_mps)), ...
        'FontWeight', 'normal');
    if k == 1
        ylabel(ax, 'Position (m)');
        lg = legend(ax, {'Reference', 'Kalman estimate', 'ToF-measured', 'Commanded'}, ...
            'Box', 'off', 'NumColumns', 4, 'FontSize', 8);
        lg.Layout.Tile = 'north';
    end

    ax = nexttile(tl, n + k);
    pitchAx(k) = ax;
    hold(ax, 'on');
    shade(ax, 0, moveEnd - moveStart, c.move);
    plot(ax, tt(b), T.pitch_deg(b) - T.target_deg(b), '-', 'Color', c.kf, 'LineWidth', 1);
    grid(ax, 'on');
    box(ax, 'on');
    xlabel(ax, 'Time from start of move (s)');
    if k == 1
        ylabel(ax, 'Pitch (°)');
    end
end
linkaxes(posAx, 'y');
ylim(posAx(1), range + 0.05 * diff(range) * [-1 1]);
linkaxes(pitchAx, 'y');
linkaxes([posAx pitchAx], 'x');
xlim(posAx(1), [min(cellfun(@(r) r.T.t_s(1) - r.T.t_s(find(r.T.phase == "move", 1)), runs)) ...
    max(cellfun(@(r) r.T.t_s(end) - r.T.t_s(find(r.T.phase == "move", 1)), runs))]);
set([posAx pitchAx], 'FontSize', 8);
end

function shade(ax, t0, t1, color)
xregion(ax, t0, t1, 'FaceColor', color, 'FaceAlpha', 0.12, 'HandleVisibility', 'off');
end
