function fig = plot_still_sway(runs, ms)
%PLOT_STILL_SWAY Sway in the still phase before each drive or turn.
%   fig = PLOT_STILL_SWAY(runs, ms) takes LOAD_RUN structs and their
%   RUN_METRICS and draws, per run, the pitch spread and the position spread
%   in the "pre" phase (about 2 s of standing before the move), coloured by
%   whether the controller used the ToF. Position: bars are the Kalman
%   estimate, dots the ToF-measured position where there were at least 10
%   valid ToF measurements. A run with the ToF on in the controller but fewer
%   than 50 valid ToF measurements in that phase (a 2 s phase has about 100)
%   is drawn pale: the ToF was switched on but hardly used.

c = plot_colors();
n = numel(runs);
ids = cellfun(@(r) r.id, runs);
on = cellfun(@(r) r.use_tof, runs);
pitch = cellfun(@(m) m.pre_pitch_std_deg, ms);
kf = cellfun(@(m) m.pre_kf_std_mm, ms);
tof = cellfun(@(m) m.pre_tof_std_mm, ms);
nTof = cellfun(@(m) m.pre_tof_n, ms);
unused = on & nTof < 50;

fig = figure('Color', 'w', 'Units', 'centimeters', 'Position', [2 2 16 8], ...
    'Name', 'Still-phase sway');
tl = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
x = 1:n;
labels = compose('%03d', ids);

ax1 = nexttile(tl);
bars(ax1, x, pitch, on, unused, c);
ylabel(ax1, 'Pitch std (°)');
ylim(ax1, [0 1.25 * max(pitch)]);
set(ax1, 'XTick', x, 'XTickLabel', {});

ax2 = nexttile(tl);
bars(ax2, x, kf, on, unused, c);
hold(ax2, 'on');
plot(ax2, x, tof, 'o', 'MarkerSize', 4, 'MarkerFaceColor', c.tof, ...
    'MarkerEdgeColor', 'none');
ylabel(ax2, 'Position std (mm)');
set(ax2, 'XTick', x, 'XTickLabel', labels);
xlabel(ax2, 'Run');

% Legend from dummy handles, so it does not depend on which bars exist
hold(ax1, 'on');
h = [bar(ax1, NaN, NaN, 'FaceColor', c.tofOff, 'EdgeColor', 'none') ...
     bar(ax1, NaN, NaN, 'FaceColor', c.tofOn, 'EdgeColor', 'none') ...
     bar(ax1, NaN, NaN, 'FaceColor', pale(c.tofOn), 'EdgeColor', c.tofOn) ...
     plot(ax1, NaN, NaN, 'o', 'MarkerSize', 4, 'MarkerFaceColor', c.tof, ...
        'MarkerEdgeColor', 'none')];
legend(ax1, h, {'ToF off', 'ToF on', 'ToF on, <50 valid ToF readings', ...
    'ToF-measured (lower panel)'}, 'Location', 'northwest', 'Box', 'off', ...
    'NumColumns', 2);
linkaxes([ax1 ax2], 'x');
xlim(ax1, [0.4 n + 0.6]);
set([ax1 ax2], 'FontSize', 8);
grid(ax1, 'on');
grid(ax2, 'on');
end

function bars(ax, x, y, on, unused, c)
hold(ax, 'on');
for k = 1:numel(x)
    if unused(k)
        bar(ax, x(k), y(k), 0.7, 'FaceColor', pale(c.tofOn), 'EdgeColor', c.tofOn);
    elseif on(k)
        bar(ax, x(k), y(k), 0.7, 'FaceColor', c.tofOn, 'EdgeColor', 'none');
    else
        bar(ax, x(k), y(k), 0.7, 'FaceColor', c.tofOff, 'EdgeColor', 'none');
    end
end
box(ax, 'on');
end

function p = pale(color)
p = 1 - 0.35 * (1 - color);
end
