function fig = plot_deadreckoning(runs)
%PLOT_DEADRECKONING Kalman dead-reckoning against the ToF, ToF-off drive runs.
%   fig = PLOT_DEADRECKONING(runs) takes LOAD_RUN structs of drive runs where
%   the controller did not use the ToF. Left: Kalman travel against
%   ToF-measured travel, at the ToF's own measurement times; on the dashed
%   line they agree. Right: their difference (Kalman minus ToF) against the
%   ToF-measured distance travelled. Both start at zero at each run's first
%   valid ToF measurement (LOAD_RUN aligns the ToF to the estimate there), so
%   for a run whose wall came into range late, the comparison covers only the
%   rest of the run. Each ToF measurement is one dot.

c = plot_colors();
n = numel(runs);
cols = lines(n);
fig = figure('Color', 'w', 'Units', 'centimeters', 'Position', [2 2 16 7], ...
    'Name', 'Dead reckoning against the ToF');
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax1 = nexttile(tl);
hold(ax1, 'on');
ax2 = nexttile(tl);
hold(ax2, 'on');
names = strings(1, n);
lim = 0;
for k = 1:n
    r = runs{k};
    T = r.T;
    b = r.bal;
    ok = ~isnan(r.tof.pos) & r.tof.t >= T.t_s(find(b, 1)) & r.tof.t <= T.t_s(find(b, 1, 'last'));
    tt = r.tof.t(ok);
    tofPos = r.tof.pos(ok);
    kfPos = interp1(T.t_s(b), T.kf_x_m(b), tt);
    tof0 = tofPos(1);
    kf0 = kfPos(1);
    tofTravel = tofPos - tof0;
    kfTravel = kfPos - kf0;
    plot(ax1, tofTravel, kfTravel, '.', 'Color', cols(k, :), 'MarkerSize', 4);
    plot(ax2, abs(tofTravel), 100 * (kfTravel - tofTravel), '.', 'Color', cols(k, :), ...
        'MarkerSize', 4);
    names(k) = sprintf('Run %03d', r.id);
    lim = max([lim; abs(tofTravel); abs(kfTravel)], [], 'omitnan');
end
lim = ceil(lim * 10) / 10;
plot(ax1, [-lim lim], [-lim lim], '--', 'Color', c.ref);
axis(ax1, 'equal');
xlim(ax1, [-lim lim]);
ylim(ax1, [-lim lim]);
xlabel(ax1, 'ToF-measured travel (m)');
ylabel(ax1, 'Kalman travel (m)');
% Legend from bigger dummy dots, so the colours are readable
h = gobjects(1, n);
for k = 1:n
    h(k) = plot(ax1, NaN, NaN, '.', 'Color', cols(k, :), 'MarkerSize', 14);
end
legend(ax1, h, names, 'Location', 'northwest', 'Box', 'off');
yline(ax2, 0, '--', 'Color', c.ref);
xlabel(ax2, 'ToF-measured distance travelled (m)');
ylabel(ax2, 'Kalman minus ToF (cm)');
grid(ax1, 'on');
grid(ax2, 'on');
box(ax1, 'on');
box(ax2, 'on');
set([ax1 ax2], 'FontSize', 8);
end
