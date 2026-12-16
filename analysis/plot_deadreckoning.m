function fig = plot_deadreckoning(runs, ms)
%PLOT_DEADRECKONING Kalman dead-reckoning against the ToF, ToF-off drive runs.
%   fig = PLOT_DEADRECKONING(runs, ms) takes LOAD_RUN structs and RUN_METRICS
%   of drive runs where the controller did not use the ToF. It draws the
%   Kalman travel minus the ToF-measured travel against the ToF-measured
%   travel, one dot per ToF measurement, coloured by the commanded speed.
%   Forward drives go to the right and backward drives to the left. Both
%   travels start at zero where the robot stood before the move.

c = plot_colors();
fig = figure('Color', 'w', 'Units', 'centimeters', 'Position', [2 2 16 7], ...
    'Name', 'Dead reckoning against the ToF');
ax = axes(fig);
hold(ax, 'on');
speeds = cellfun(@(m) abs(m.cmd_speed_mps), ms);
colors = [c.kf; c.tof];
levels = unique(round(speeds, 2));
h = gobjects(1, numel(levels));
for k = 1:numel(runs)
    r = runs{k};
    T = r.T;
    t = T.t_s;
    level = find(levels == round(speeds(k), 2));
    pre = find(T.phase == "pre" & r.bal);
    t1 = t(pre(end));
    tofStart = median(r.tof.pos(r.tof.t >= t1 - 1 & r.tof.t <= t1));
    kfStart = mean(T.kf_x_m(pre(t(pre) >= t1 - 1)));
    use = ~isnan(r.tof.pos) & r.tof.t >= t1;
    tofTravel = r.tof.pos(use) - tofStart;
    kfTravel = interp1(t(r.bal), T.kf_x_m(r.bal), r.tof.t(use)) - kfStart;
    plot(ax, tofTravel, 100 * (kfTravel - tofTravel), '.', ...
        'Color', colors(level, :), 'MarkerSize', 5);
    [~, far] = max(abs(tofTravel));
    text(ax, tofTravel(far), 100 * (kfTravel(far) - tofTravel(far)), ...
        sprintf('  %03d  ', r.id), 'FontSize', 8, 'HorizontalAlignment', ...
        char(ifelse(tofTravel(far) > 0, "left", "right")));
end
for k = 1:numel(levels)
    h(k) = plot(ax, NaN, NaN, '.', 'Color', colors(k, :), 'MarkerSize', 14);
end
yline(ax, 0, '--', 'Color', c.ref);
xline(ax, 0, ':', 'Color', c.ref);
legend(ax, h, compose('%.1f m/s', levels), 'Location', 'northwest', 'Box', 'off');
xlabel(ax, 'ToF-measured travel (m)');
ylabel(ax, 'Kalman minus ToF (cm)');
grid(ax, 'on');
box(ax, 'on');
xlim(ax, [-0.6 0.6]);
set(ax, 'FontSize', 8);
end

function v = ifelse(cond, a, b)
if cond
    v = a;
else
    v = b;
end
end
