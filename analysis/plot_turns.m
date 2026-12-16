function fig = plot_turns(runs, ms)
%PLOT_TURNS Turn runs overlaid: heading, position and pitch over time.
%   fig = PLOT_TURNS(runs, ms) takes LOAD_RUN structs of turn runs and their
%   RUN_METRICS. Time is from the start of each run's move. Top: heading
%   change by the robot's gyro from the last second before the move, with
%   the commanded angles dashed. Middle: Kalman position from the same
%   start, positive forward. Bottom: pitch minus target. A run that stopped
%   balancing ends with a cross; the pitch panel is limited to +-15 deg, so a
%   fall leaves it.

c = plot_colors();
n = numel(runs);
cols = lines(n);
fig = figure('Color', 'w', 'Units', 'centimeters', 'Position', [2 2 16 13], ...
    'Name', 'Turns');
tl = tiledlayout(fig, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
axH = nexttile(tl);
hold(axH, 'on');
axX = nexttile(tl);
hold(axX, 'on');
axP = nexttile(tl);
hold(axP, 'on');
names = strings(1, n);
cmds = [];
for k = 1:n
    r = runs{k};
    m = ms{k};
    T = r.T;
    b = r.bal;
    t = T.t_s;
    moveStart = find(T.phase == "move", 1);
    pre = find(T.phase == "pre" & b);
    startIdx = pre(t(pre) >= t(pre(end)) - 1);
    tt = t - t(moveStart);
    yaw = rad2deg(unwrap(deg2rad(T.yaw_deg)));
    yaw = yaw - mean(yaw(startIdx));
    x = T.kf_x_m - mean(T.kf_x_m(startIdx), 'omitnan');
    pitch = T.pitch_deg - T.target_deg;
    last = find(b, 1, 'last');
    show = 1:last;
    plot(axH, tt(show), yaw(show), '-', 'Color', cols(k, :), 'LineWidth', 1.1);
    plot(axX, tt(show), x(show), '-', 'Color', cols(k, :), 'LineWidth', 1.1);
    plot(axP, tt(show), pitch(show), '-', 'Color', cols(k, :), 'LineWidth', 0.8);
    if ~isnan(m.fell_after_s)
        plot(axX, tt(last), x(last), 'x', 'Color', cols(k, :), 'MarkerSize', 9, ...
            'LineWidth', 1.5, 'HandleVisibility', 'off');
        plot(axP, tt(last), pitch(last), 'x', 'Color', cols(k, :), 'MarkerSize', 9, ...
            'LineWidth', 1.5, 'HandleVisibility', 'off');
    end
    names(k) = sprintf('Run %03d: %+g° at %g °/s', r.id, m.commanded, ...
        round(abs(m.commanded) / m.move_time_s));
    cmds(end + 1) = m.commanded; %#ok<AGROW>
end
for cmd = unique(cmds)
    yline(axH, cmd, '--', 'Color', c.ref, 'HandleVisibility', 'off');
end
ylabel(axH, 'Heading (°)');
ylabel(axX, 'Position (m)');
ylabel(axP, 'Pitch (°)');
xlabel(axP, 'Time from start of turn (s)');
lg = legend(axH, names, 'Box', 'off', 'FontSize', 8);
lg.Layout.Tile = 'north';
lg.NumColumns = 2;
linkaxes([axH axX axP], 'x');
xlim(axH, [-2 max(cellfun(@(r) r.T.t_s(end) - r.T.t_s(find(r.T.phase == "move", 1)), runs))]);
ylim(axP, [-15 15]);
for ax = [axH axX axP]
    grid(ax, 'on');
    box(ax, 'on');
end
set([axH axX axP], 'FontSize', 8);
end
