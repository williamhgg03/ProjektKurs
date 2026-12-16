function fig = plot_turns(runs, ms)
%PLOT_TURNS Turn runs over time, ToF off (left) and ToF on (right).
%   fig = PLOT_TURNS(runs, ms) takes LOAD_RUN structs of turn runs and their
%   RUN_METRICS. Time is from the start of each run's move. Top: heading
%   change by the robot's gyro from the last second before the move, with
%   the commanded angles dashed. Middle: Kalman position from the same
%   start, positive forward. Bottom: pitch minus target. Left turns are
%   orange and right turns blue; slow turns (below 20 deg/s) are thin and
%   dashed. A run that stopped balancing ends with a cross. The legend names
%   the turns, not the runs, so it holds for both columns.

c = plot_colors();
fig = figure('Color', 'w', 'Units', 'centimeters', 'Position', [2 2 16 13], ...
    'Name', 'Turns');
tl = tiledlayout(fig, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = gobjects(3, 2);
for row = 1:3
    for col = 1:2
        ax(row, col) = nexttile(tl);
        hold(ax(row, col), 'on');
        grid(ax(row, col), 'on');
        box(ax(row, col), 'on');
    end
end
xEnd = 0;
names = strings(0);
entries = gobjects(0);
for k = 1:numel(runs)
    r = runs{k};
    m = ms{k};
    T = r.T;
    b = r.bal;
    t = T.t_s;
    col = 1 + r.use_tof;
    moveStart = find(T.phase == "move", 1);
    pre = find(T.phase == "pre" & b);
    startIdx = pre(t(pre) >= t(pre(end)) - 1);
    tt = t - t(moveStart);
    xEnd = max(xEnd, tt(end));
    yaw = rad2deg(unwrap(deg2rad(T.yaw_deg)));
    yaw = yaw - mean(yaw(startIdx));
    x = T.kf_x_m - mean(T.kf_x_m(startIdx), 'omitnan');
    pitch = T.pitch_deg - T.target_deg;
    last = find(b, 1, 'last');
    show = 1:last;
    rate = round(abs(m.commanded) / m.move_time_s);
    if m.commanded > 0
        color = c.turnLeft;
    else
        color = c.turnRight;
    end
    style = {'-', 'Color', color, 'LineWidth', 1.2};
    if rate < 20
        style = {'--', 'Color', color, 'LineWidth', 0.8};
    end
    yline(ax(1, col), m.commanded, ':', 'Color', c.ref, 'HandleVisibility', 'off');
    line = plot(ax(1, col), tt(show), yaw(show), style{:});
    name = sprintf("%+g° at %g °/s", m.commanded, rate);
    if ~ismember(name, names)
        names(end + 1) = name; %#ok<AGROW>
        entries(end + 1) = line; %#ok<AGROW>
    end
    plot(ax(2, col), tt(show), x(show), style{:});
    plot(ax(3, col), tt(show), pitch(show), style{:});
    if ~isnan(m.fell_after_s)
        plot(ax(2, col), tt(last), x(last), 'x', 'Color', color, 'MarkerSize', 9, ...
            'LineWidth', 1.5, 'HandleVisibility', 'off');
    end
end
title(ax(1, 1), 'ToF off', 'FontWeight', 'normal');
title(ax(1, 2), 'ToF on', 'FontWeight', 'normal');
ylabel(ax(1, 1), 'Heading (°)');
ylabel(ax(2, 1), 'Position (m)');
ylabel(ax(3, 1), 'Pitch (°)');
xlabel(ax(3, 1), 'Time from start of turn (s)');
xlabel(ax(3, 2), 'Time from start of turn (s)');
for col = 1:2
    ylim(ax(1, col), [-120 120]);
    yticks(ax(1, col), -90:90:90);
end
[names, order] = sort(names);
lg = legend(ax(1, 1), entries(order), names, 'Box', 'off', 'FontSize', 8, ...
    'NumColumns', numel(names));
lg.Layout.Tile = 'north';
for row = 1:3
    linkaxes(ax(row, :), 'y');
end
linkaxes(ax(:), 'x');
xlim(ax(1, 1), [-2 ceil(xEnd)]);
set(ax(:), 'FontSize', 8);
end
