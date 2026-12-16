function fig = plot_turn_tof(runs, ms)
%PLOT_TURN_TOF What the ToF does in a turn: the same turn with it off and on.
%   fig = PLOT_TURN_TOF(runs, ms) takes LOAD_RUN structs of turn runs and
%   their RUN_METRICS, one column per run. Top: the distance the ToF measures
%   to whatever is behind the robot. Middle: Kalman position from where the
%   robot stood before the turn, positive forward. Bottom: pitch minus
%   target. Time is from the start of the turn; grey is the move phase.

c = plot_colors();
n = numel(runs);
fig = figure('Color', 'w', 'Units', 'centimeters', 'Position', [2 2 16 11], ...
    'Name', 'ToF in a turn');
tl = tiledlayout(fig, 3, n, 'TileSpacing', 'compact', 'Padding', 'compact');
onOff = ["off" "on"];
ax = gobjects(3, n);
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
    for row = 1:3
        ax(row, k) = nexttile(tl, (row - 1) * n + k);
        hold(ax(row, k), 'on');
        xregion(ax(row, k), 0, moveEnd - moveStart, 'FaceColor', c.move, ...
            'FaceAlpha', 0.12, 'HandleVisibility', 'off');
        grid(ax(row, k), 'on');
        box(ax(row, k), 'on');
    end
    plot(ax(1, k), r.tof.t - moveStart, r.tof.x, '.', 'Color', c.tof, 'MarkerSize', 5);
    plot(ax(2, k), tt(b), T.kf_x_m(b) - x0, '-', 'Color', c.kf, 'LineWidth', 1.2);
    plot(ax(3, k), tt(b), T.pitch_deg(b) - T.target_deg(b), '-', 'Color', c.kf, ...
        'LineWidth', 1);
    title(ax(1, k), sprintf('Run %03d, ToF %s: %+g° at %g °/s', r.id, ...
        onOff(r.use_tof + 1), m.commanded, round(abs(m.commanded) / m.move_time_s)), ...
        'FontWeight', 'normal');
    xlabel(ax(3, k), 'Time from start of turn (s)');
end
ylabel(ax(1, 1), 'ToF distance (m)');
ylabel(ax(2, 1), 'Position (m)');
ylabel(ax(3, 1), 'Pitch (°)');
for row = 1:3
    linkaxes(ax(row, :), 'y');
end
linkaxes(ax(:), 'x');
ylim(ax(1, 1), [0 1.1]);
xlim(ax(1, 1), [-5 max(cellfun(@(r) r.T.t_s(end) - r.T.t_s(find(r.T.phase == "move", 1)), runs))]);
set(ax(:), 'FontSize', 8);
end
