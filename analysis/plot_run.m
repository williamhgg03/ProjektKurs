function fig = plot_run(run, m)
%PLOT_RUN Time series of one test run (see LOAD_RUN and RUN_METRICS).
%   Panels: position, pitch, speed, motor duty and heading. Grey shading is
%   the moving phase of a drive or turn, red shading where the robot was not
%   balancing. Stand-still positions are in mm from the start, drive and
%   turn positions in m from the start of the move.

c = plot_colors();
T = run.T;
t = T.t_s;
b = run.bal;
still = run.kind == "stand_still";

fig = figure('Color', 'w', 'Units', 'centimeters', 'Position', [2 2 18 22], ...
    'Name', run.label);
tl = tiledlayout(fig, 5, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, run.label, 'FontWeight', 'bold');
subtitle(tl, summary_line(run, m));

% Position, relative to the estimate where the comparison starts
if still
    scale = 1000;
    unit = 'mm';
    startIdx = find(b & t <= t(find(b, 1)) + 1);
else
    scale = 1;
    unit = 'm';
    pre = find(T.phase == "pre" & b);
    if isempty(pre)
        startIdx = find(b, 1);
    else
        startIdx = pre(t(pre) >= t(pre(end)) - 1);
    end
end
x0 = mean(T.kf_x_m(startIdx), 'omitnan');
if isnan(x0)
    x0 = 0;
end

ax = gobjects(5, 1);
ax(1) = nexttile(tl);
hold(ax(1), 'on');
h = gobjects(0);
if any(~isnan(run.tof.pos))
    h(end+1) = plot(ax(1), run.tof.t, (run.tof.pos - x0) * scale, '.', ...
        'Color', c.tof, 'MarkerSize', 5, 'DisplayName', 'ToF (measured)');
end
h(end+1) = plot(ax(1), t, (masked(T.kf_x_m, b) - x0) * scale, 'Color', c.kf, ...
    'LineWidth', 1, 'DisplayName', 'Kalman estimate');
if ~still
    h(end+1) = plot(ax(1), t, (masked(T.ref_x_m, b) - x0) * scale, '--', ...
        'Color', c.ref, 'DisplayName', 'reference');
end
ylabel(ax(1), sprintf('position (%s)', unit));
legend(h, 'Location', 'best', 'Box', 'off');

ax(2) = nexttile(tl);
hold(ax(2), 'on');
plot(ax(2), t, masked(T.pitch_deg - T.target_deg, b), 'Color', c.tof, ...
    'DisplayName', 'IMU pitch - target');
plot(ax(2), t, masked(T.kf_pitch_deg, b), 'Color', c.kf, ...
    'DisplayName', 'Kalman pitch');
yline(ax(2), 0, ':', 'HandleVisibility', 'off');
ylabel(ax(2), 'pitch (°)');
legend(ax(2), 'Location', 'best', 'Box', 'off');

ax(3) = nexttile(tl);
hold(ax(3), 'on');
plot(ax(3), t, masked(T.kf_v_mps, b), 'Color', c.kf, 'DisplayName', 'Kalman speed');
plot(ax(3), t, masked(T.ref_v_mps, b), '--', 'Color', c.ref, ...
    'DisplayName', 'reference speed');
ylabel(ax(3), 'speed (m/s)');
legend(ax(3), 'Location', 'best', 'Box', 'off');

ax(4) = nexttile(tl);
hold(ax(4), 'on');
plot(ax(4), t, T.u_left, 'Color', c.left, 'DisplayName', 'left');
plot(ax(4), t, T.u_right, 'Color', c.right, 'DisplayName', 'right');
yline(ax(4), 0, ':', 'HandleVisibility', 'off');
ylabel(ax(4), 'motor duty');
legend(ax(4), 'Location', 'best', 'Box', 'off');

ax(5) = nexttile(tl);
yaw = rad2deg(unwrap(deg2rad(T.yaw_deg)));
yawStart = yaw(startIdx(end));
plot(ax(5), t, yaw - yawStart, 'Color', c.kf);
ylabel(ax(5), 'heading change (°)');
xlabel(ax(5), 'time (s)');

for a = ax'
    grid(a, 'on');
    box(a, 'on');
    shade(a, t, T.phase == "move", c.move);
    shade(a, t, ~b, c.notBalancing);
end
linkaxes(ax, 'x');
xlim(ax(1), [t(1) t(end)]);
end

function y = masked(y, keep)
% The estimate means nothing while the robot is not balancing
y(~keep) = NaN;
end

function shade(ax, t, mask, color)
d = diff([false; mask(:); false]);
starts = find(d == 1);
stops = find(d == -1) - 1;
for k = 1:numel(starts)
    xregion(ax, t(starts(k)), t(stops(k)), 'FaceColor', color, ...
        'FaceAlpha', 0.12, 'HandleVisibility', 'off');
end
end

function s = summary_line(run, m)
if run.kind == "stand_still"
    s = {sprintf('pitch std %.2f° · position std %.1f mm · drift %+.1f mm', ...
        m.pitch_std_deg, m.pos_std_mm, m.pos_drift_mm), ...
        sprintf('estimate error std %.1f mm · strongest sway %.1f mm, period %.1f s', ...
        m.est_err_std_mm, m.sway_amp_mm, m.sway_period_s)};
elseif run.kind == "drive"
    s = {sprintf('travel: commanded %s · reference %.3f m · Kalman %.3f m · ToF %s', ...
        value_or_dash(m.commanded, '%.3f m'), m.ref_travel_m, m.kf_travel_m, ...
        value_or_dash(m.tof_travel_m, '%.3f m')), ...
        sprintf('heading change %.1f° · pitch std %.2f°', m.yaw_deg, m.pitch_std_deg)};
else
    s = sprintf('commanded %s · gyro %.1f° · move %.1f s · pitch std %.2f°', ...
        value_or_dash(m.commanded, '%.1f°'), m.yaw_deg, m.move_time_s, m.pitch_std_deg);
end
end

function s = value_or_dash(v, fmt)
if isnan(v)
    s = '–';
else
    s = sprintf(fmt, v);
end
end
