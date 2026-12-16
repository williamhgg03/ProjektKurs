function m = run_metrics(run)
%RUN_METRICS Numbers that describe one test run (see LOAD_RUN).
%   Every run gets the same fields, NaN where one does not apply, so the
%   results of several runs make one table: struct2table([m1 m2 ...]).
%   Statistics use only the samples where the robot was balancing.
%
%   All runs
%     pitch_std_deg, pitch_max_deg  pitch minus target: spread, largest
%     pitch_offset_deg   mean pitch minus target. Not zero means the trim is
%                        not the robot's balance point.
%     duty_rms           RMS motor duty of both wheels (0..1)
%     duty_flips_hz      sign changes of the mean duty per second
%     duty_diff_rms      RMS of left minus right duty (steering effort)
%     kf_ref_offset_mm   mean of the estimate minus the position reference
%     est_err_std_mm     spread of the Kalman estimate minus the ToF position
%     est_err_drift_mm   how much that error grew from the first to the last
%                        5 s
%   Stand still (ToF = the robot's real position, see LOAD_RUN)
%     pos_std_mm, pos_range_mm, pos_drift_mm  ToF position: spread, max-min,
%                        mean of the last 5 s minus the first 5 s (longer
%                        than a sway, so its phase does not count as drift)
%     kf_std_mm, kf_drift_mm   the same for the Kalman estimate
%     sway_period_s, sway_amp_mm   strongest slow oscillation of the ToF
%                        position (0.1..3 Hz) and its amplitude
%     yaw_std_deg, yaw_drift_deg
%   Drive and turn (start = last second before the move, end = last second)
%     commanded          distance (m) or angle (deg), NaN if not known
%     move_time_s        from the drive command arriving to the halt arriving
%     ref_travel_m, kf_travel_m, tof_travel_m   distance by the reference,
%                        estimate and ToF, positive forward
%     kf_error_m, tof_error_m   travel minus commanded
%     overshoot_m        furthest past the commanded distance (estimate)
%     yaw_deg, yaw_error_deg, overshoot_deg   heading change by the robot's
%                        gyro, positive left
%     cmd_speed_mps      largest reference speed during the move (signed)
%     ref_lead_max_m     largest |reference - estimate| after the move started
%     end_speed_mps      mean estimated speed over the end window: not ~0
%                        means the robot had not settled when the run ended
%     pos_dev_max_m      largest |estimate - start| after the move started,
%                        signed (positive forward)
%     fell_after_s       from the end of the move (the halt arriving) to the
%                        first sample that is not balancing; NaN if none
%   Drive and turn, still phase before the move ("pre", about 2 s)
%     pre_pitch_std_deg  pitch spread
%     pre_kf_std_mm      spread of the Kalman position
%     pre_tof_std_mm, pre_tof_n   spread of the ToF position and how many
%                        valid ToF measurements it is from

T = run.T;
b = run.bal;
t = T.t_s;
tb = t(b);
window = 1;        % s, start and end values of a drive or turn
driftWindow = 5;   % s, start and end of a stand still: longer than a sway

m = struct();
m.id = run.id;
m.kind = run.kind;
m.use_tof = run.use_tof;
m.note = run.note;
m.duration_s = t(end) - t(1);
m.samples = height(T);
m.dropped = sum(T.dropped, 'omitnan');
m.balancing_pct = 100 * mean(b);
m.tof_valid_pct = 100 * height(run.tof) / run.tof_measured;
names = ["pitch_std_deg" "pitch_max_deg" "pitch_offset_deg" "duty_rms" ...
    "duty_flips_hz" "duty_diff_rms" "kf_ref_offset_mm" "est_err_std_mm" ...
    "est_err_drift_mm" "pos_std_mm" "pos_range_mm" "pos_drift_mm" ...
    "kf_std_mm" "kf_drift_mm" "sway_period_s" "sway_amp_mm" "yaw_std_deg" ...
    "yaw_drift_deg" "commanded" "move_time_s" "ref_travel_m" "kf_travel_m" ...
    "tof_travel_m" "kf_error_m" "tof_error_m" "overshoot_m" "yaw_deg" ...
    "yaw_error_deg" "overshoot_deg" "cmd_speed_mps" "ref_lead_max_m" ...
    "end_speed_mps" "pre_pitch_std_deg" "pre_kf_std_mm" "pre_tof_std_mm" ...
    "pre_tof_n" "pos_dev_max_m" "fell_after_s"];
for n = names
    m.(n) = NaN;
end
if nnz(b) < 2
    return
end
% A short run gets shorter windows, so the start and end do not overlap
driftWindow = min(driftWindow, (tb(end) - tb(1)) / 4);

pe = T.pitch_deg(b) - T.target_deg(b);
m.pitch_std_deg = std(pe, 1);
m.pitch_max_deg = max(abs(pe));
m.pitch_offset_deg = mean(pe);
uL = T.u_left(b);
uR = T.u_right(b);
u = (uL + uR) / 2;
m.duty_rms = sqrt(mean((uL.^2 + uR.^2) / 2));
m.duty_flips_hz = nnz(u(1:end-1) .* u(2:end) < 0) / (tb(end) - tb(1));
m.duty_diff_rms = sqrt(mean((uL - uR).^2));
m.kf_ref_offset_mm = 1000 * mean(T.kf_x_m(b) - T.ref_x_m(b), 'omitnan');

% Estimator error against the ToF, at the ToF's own times
tof = run.tof(~isnan(run.tof.pos) & run.tof.t >= tb(1) & run.tof.t <= tb(end), :);
if height(tof) >= 10
    err = interp1(tb, T.kf_x_m(b), tof.t) - tof.pos;
    m.est_err_std_mm = 1000 * std(err, 1, 'omitnan');
    m.est_err_drift_mm = 1000 * (mean(err(tof.t >= tof.t(end) - driftWindow), 'omitnan') ...
        - mean(err(tof.t <= tof.t(1) + driftWindow), 'omitnan'));
end

yaw = unwrap_deg(T.yaw_deg);

if run.kind == "stand_still"
    kf = T.kf_x_m(b);
    head = tb <= tb(1) + driftWindow;
    tail = tb >= tb(end) - driftWindow;
    m.kf_std_mm = 1000 * std(kf, 1);
    m.kf_drift_mm = 1000 * (mean(kf(tail)) - mean(kf(head)));
    if height(tof) >= 10
        m.pos_std_mm = 1000 * std(tof.pos, 1);
        m.pos_range_mm = 1000 * (max(tof.pos) - min(tof.pos));
        m.pos_drift_mm = 1000 * (mean(tof.pos(tof.t >= tof.t(end) - driftWindow)) ...
            - mean(tof.pos(tof.t <= tof.t(1) + driftWindow)));
        [f, amp] = position_spectrum(tof.t, tof.pos);
        band = f >= 0.1 & f <= 3;
        if any(band)
            fb = f(band);
            ab = amp(band);
            [peak, i] = max(ab);
            m.sway_period_s = 1 / fb(i);
            m.sway_amp_mm = 1000 * peak;
        end
    end
    yb = yaw(b);
    m.yaw_std_deg = std(yb, 1);
    m.yaw_drift_deg = yb(end) - yb(1);
    return
end

% Drive and turn: phases come from the command version the robot acted on
pre = find(T.phase == "pre" & b);
moveStart = find(T.phase == "move", 1);
settleStart = find(T.phase == "settle", 1);
if isempty(pre) || isempty(moveStart)
    return
end
preEnd = pre(end);
if ~isempty(settleStart)
    m.move_time_s = t(settleStart) - t(moveStart);
end
startIdx = pre(t(pre) >= t(preEnd) - window);
balIdx = find(b);
endIdx = balIdx(t(balIdx) >= t(balIdx(end)) - window);
m.commanded = run.commanded;
m.ref_travel_m = mean(T.ref_x_m(endIdx), 'omitnan') - mean(T.ref_x_m(startIdx), 'omitnan');
x0 = mean(T.kf_x_m(startIdx), 'omitnan');
m.kf_travel_m = mean(T.kf_x_m(endIdx), 'omitnan') - x0;
if height(tof) >= 10
    tofStart = tof.pos(tof.t >= t(preEnd) - window & tof.t <= t(preEnd));
    tofEnd = tof.pos(tof.t >= t(endIdx(1)));
    if ~isempty(tofStart) && ~isempty(tofEnd)
        m.tof_travel_m = median(tofEnd) - median(tofStart);
    end
end
mv = find(T.phase == "move");
[~, i] = max(abs(T.ref_v_mps(mv)));
m.cmd_speed_mps = T.ref_v_mps(mv(i));
after = moveStart:balIdx(end);
after = after(b(after));
m.ref_lead_max_m = max(abs(T.ref_x_m(after) - T.kf_x_m(after)));
m.end_speed_mps = mean(T.kf_v_mps(endIdx), 'omitnan');
dev = T.kf_x_m(after) - x0;
[~, i] = max(abs(dev));
m.pos_dev_max_m = dev(i);
if ~isempty(settleStart)
    down = find(~b & (1:height(T))' > moveStart, 1);
    if ~isempty(down)
        m.fell_after_s = t(down) - t(settleStart);
    end
end
m.pre_pitch_std_deg = std(T.pitch_deg(pre), 1);
m.pre_kf_std_mm = 1000 * std(T.kf_x_m(pre), 1);
preTof = run.tof.pos(~isnan(run.tof.pos) & run.tof.t >= t(pre(1)) & run.tof.t <= t(preEnd));
m.pre_tof_n = numel(preTof);
if numel(preTof) >= 10
    m.pre_tof_std_mm = 1000 * std(preTof, 1);
end
% From the last standing sample, so the start of the move is included
path = yaw(preEnd:balIdx(end)) - yaw(preEnd);
m.yaw_deg = path(end);

c = m.commanded;
if ~isnan(c)
    if run.kind == "drive"
        m.kf_error_m = m.kf_travel_m - c;
        m.tof_error_m = m.tof_travel_m - c;
        progress = (T.kf_x_m(preEnd:balIdx(end)) - x0) * sign(c);
        m.overshoot_m = max(max(progress) - abs(c), 0);
    elseif run.kind == "turn"
        m.yaw_error_deg = m.yaw_deg - c;
        m.overshoot_deg = max(max(path * sign(c)) - abs(c), 0);
    end
end
end

function y = unwrap_deg(y)
y = rad2deg(unwrap(deg2rad(y)));
end
