function figs = plot_comparison(runs, ms)
%PLOT_COMPARISON Figures that compare stand-still runs side by side.
%   figs = PLOT_COMPARISON(runs, ms) takes cell arrays of LOAD_RUN structs and
%   their RUN_METRICS and returns a struct of figures:
%     position  ToF position over time, one panel per run, same scale
%     metrics   bar charts of the main numbers
%     spectrum  amplitude spectrum of the ToF position (shows sways)
%     pitch     distribution of pitch minus target

c = plot_colors();
n = numel(runs);
tags = strings(n, 1);
colors = zeros(n, 3);
for k = 1:n
    tags(k) = short_tag(runs{k});
    if runs{k}.use_tof
        colors(k, :) = c.tofOn;
    else
        colors(k, :) = c.tofOff;
    end
end

% --- Position over time ------------------------------------------------------
figs.position = figure('Color', 'w', 'Units', 'centimeters', ...
    'Position', [2 2 18 4 + 3.5 * n], 'Name', 'Stand still: position');
tl = tiledlayout(figs.position, n, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, 'Stand still: position measured by the ToF', 'FontWeight', 'bold');
subtitle(tl, 'relative to the first second; ToF (dots) and Kalman estimate (line)');
ax = gobjects(n, 1);
for k = 1:n
    r = runs{k};
    ax(k) = nexttile(tl);
    hold(ax(k), 'on');
    tof = r.tof(~isnan(r.tof.pos), :);
    t0 = r.T.t_s(find(r.bal, 1));
    p0 = median(tof.pos(tof.t <= t0 + 1));
    kf = r.T.kf_x_m;
    kf(~r.bal) = NaN;
    plot(ax(k), r.T.t_s, (kf - p0) * 1000, 'Color', c.kf, 'LineWidth', 0.8);
    plot(ax(k), tof.t, (tof.pos - p0) * 1000, '.', 'Color', c.tof, 'MarkerSize', 4);
    yline(ax(k), 0, ':');
    title(ax(k), sprintf('%s  (std %.1f mm, drift %+.1f mm)', r.label, ...
        ms{k}.pos_std_mm, ms{k}.pos_drift_mm), 'FontWeight', 'normal');
    ylabel(ax(k), 'mm');
    grid(ax(k), 'on');
    box(ax(k), 'on');
end
xlabel(ax(n), 'time (s)');
% Same scale for every run, so they compare at a glance
yl = cell2mat(arrayfun(@(a) ylim(a), ax, 'UniformOutput', false));
linkaxes(ax, 'xy');
axis(ax(1), 'tight');
ylim(ax(1), [min(yl(:, 1)) max(yl(:, 2))]);

% --- Metrics as bars -----------------------------------------------------------
figs.metrics = figure('Color', 'w', 'Units', 'centimeters', 'Position', [2 2 18 14], ...
    'Name', 'Stand still: metrics');
tl = tiledlayout(figs.metrics, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, 'Stand still: comparison', 'FontWeight', 'bold');
subtitle(tl, notes_line(runs));
panels = {
    'pitch_std_deg', 'pitch std (°)', 2
    'pos_std_mm', 'position std, ToF (mm)', 1
    'pos_drift_mm', '|drift| over the run, ToF (mm)', 1
    'est_err_std_mm', 'estimate error std (mm)', 1
    };
for p = 1:size(panels, 1)
    a = nexttile(tl);
    v = cellfun(@(m) abs(m.(panels{p, 1})), ms);
    hb = bar(a, v, 'FaceColor', 'flat');
    hb.CData = colors;
    xticks(a, 1:n);
    xticklabels(a, compose('%03d', cellfun(@(r) r.id, runs)));
    xlabel(a, 'run');
    title(a, panels{p, 2}, 'FontWeight', 'normal');
    ylim(a, [0 max([v(:); eps]) * 1.18]);
    text(a, 1:n, v, compose(['%.' num2str(panels{p, 3}) 'f'], v), ...
        'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 8);
    grid(a, 'on');
    if p == 1
        hold(a, 'on');
        on = bar(a, NaN, 'FaceColor', c.tofOn);
        off = bar(a, NaN, 'FaceColor', c.tofOff);
        legend(a, [on off], {'ToF on', 'ToF off'}, 'Location', 'northeast', 'Box', 'off');
    end
end

% --- Spectrum ------------------------------------------------------------------
figs.spectrum = figure('Color', 'w', 'Units', 'centimeters', 'Position', [2 2 18 9], ...
    'Name', 'Stand still: sway spectrum');
a = axes(figs.spectrum);
hold(a, 'on');
lineColors = lines(n);
for k = 1:n
    r = runs{k};
    tof = r.tof(~isnan(r.tof.pos), :);
    [f, amp] = position_spectrum(tof.t, tof.pos);
    if isempty(f)
        continue
    end
    style = '-';
    if ~r.use_tof
        style = '--';
    end
    plot(a, f, amp * 1000, style, 'Color', lineColors(k, :), 'LineWidth', 1.2, ...
        'DisplayName', sprintf('%s (peak %.1f mm @ %.1f s)', tags(k), ...
        ms{k}.sway_amp_mm, ms{k}.sway_period_s));
end
set(a, 'XScale', 'log', 'YScale', 'log');
xlim(a, [0.05 5]);
yl = ylim(a);
ylim(a, [max(yl(1), 1e-2) yl(2)]);
xlabel(a, 'frequency (Hz)');
ylabel(a, 'amplitude (mm)');
title(a, 'Stand still: oscillation of the ToF position (solid: ToF on, dashed: off)', ...
    'FontWeight', 'normal');
legend(a, 'Location', 'southwest', 'Box', 'off', 'FontSize', 8);
grid(a, 'on');
box(a, 'on');

% --- Pitch distribution --------------------------------------------------------
figs.pitch = figure('Color', 'w', 'Units', 'centimeters', 'Position', [2 2 18 9], ...
    'Name', 'Stand still: pitch distribution');
a = axes(figs.pitch);
hold(a, 'on');
edges = -4:0.1:4;
for k = 1:n
    r = runs{k};
    pe = r.T.pitch_deg(r.bal) - r.T.target_deg(r.bal);
    counts = histcounts(pe, edges, 'Normalization', 'pdf');
    style = '-';
    if ~r.use_tof
        style = '--';
    end
    stairs(a, edges, [counts counts(end)], style, 'Color', lineColors(k, :), ...
        'LineWidth', 1.2, 'DisplayName', sprintf('%s (std %.2f°)', ...
        tags(k), ms{k}.pitch_std_deg));
end
xline(a, 0, ':', 'HandleVisibility', 'off');
xlabel(a, 'pitch - target (°)');
ylabel(a, 'probability density (1/°)');
title(a, 'Stand still: pitch distribution (solid: ToF on, dashed: off)', 'FontWeight', 'normal');
legend(a, 'Location', 'northeast', 'Box', 'off', 'FontSize', 8);
grid(a, 'on');
box(a, 'on');
end

function s = short_tag(r)
onOff = ["off" "on"];
s = string(sprintf('%03d ToF %s', r.id, onOff(r.use_tof + 1)));
if strlength(r.note) > 0
    s = s + " " + r.note;
end
end

function s = notes_line(runs)
% "016, 017: deadband 0 · 018, 019: deadband 0.045"
notes = cellfun(@(r) r.note, runs);
ids = cellfun(@(r) r.id, runs);
parts = strings(0);
for note = unique(notes, 'stable')'
    which = strjoin(compose('%03d', ids(notes == note)), ', ');
    if strlength(note) == 0
        note = "no note";
    end
    parts(end+1) = which + ": " + note; %#ok<AGROW>
end
s = strjoin(parts, ' · ');
end
