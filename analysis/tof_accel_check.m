function c = tof_accel_check(run)
%TOF_ACCEL_CHECK Does the ToF distance change the way the robot really moved?
%   c = TOF_ACCEL_CHECK(run) compares the two for a LOAD_RUN struct:
%     t        time (s) of each comparison
%     err_mm   ToF minus accelerometer, the run's median removed
%     max_mm   largest |err_mm| (NaN with fewer than 20 comparisons)
%     p95_mm   95th percentile of |err_mm|
%
%   Compared is how much the movement changes over 2*H = 0.4 s:
%     x(t+H) - 2 x(t) + x(t-H),
%   from the ToF distance directly, and from the accelerometer as the
%   acceleration integrated twice (a triangular weight). Unlike the distance
%   itself it does not need the speed at the start, which the accelerometer
%   cannot give. The two agree as long as the ToF keeps looking at the same
%   wall. If it starts to see another surface, the distance changes without
%   the robot having moved and they disagree.
%
%   The sensor faces backwards, so its distance grows when the robot moves
%   forwards and no sign has to be found. Nothing is fitted to the ToF. The horizontal acceleration of the axle
%   is the accelerometer turned by the pitch, minus what the rotation adds
%   at the IMU's height. The pitch is the gyro integrated, tied to the
%   logged pitch over +-TIE seconds: the logged pitch itself takes in the
%   accelerometer within about 0.5 s and would hide the acceleration.

H = 0.2;             % s
TIE = 2;             % s
G = 9.81;            % m/s^2
IMU_HEIGHT = 0.0594; % m above the axle, about the centre of mass
MOUNT = 100;         % deg, PITCH_OFFSET_DEG in config.rs
MAX_GAP = 0.1;       % s without a ToF reading: no comparison across it

c = struct('t', [], 'err_mm', [], 'max_mm', NaN, 'p95_mm', NaN);
T = run.T(run.bal, :);
t = T.t_s;
n = numel(t);
tofOk = run.tof.t >= t(1) & run.tof.t <= t(end);
tofT = run.tof.t(tofOk);
tofX = run.tof.x(tofOk);
if n < 50 || numel(tofT) < 20
    return
end

rate = T.pitch_rate_dps;
gyro = cumtrapz(t, rate);
dt = median(diff(t));
pitch = gyro + movmean(T.pitch_deg - gyro, 2 * round(TIE / dt) + 1);
rateChange = gradient(rate, t);
forward = T.ax .* cosd(pitch - MOUNT) + T.az .* sind(pitch - MOUNT);
a = G * forward - IMU_HEIGHT * ...
    (deg2rad(rateChange) .* cosd(pitch) - deg2rad(rate).^2 .* sind(pitch));

h = round(H / dt);
weight = (H - abs(-h:h)' * dt) * dt;
gapAfter = [diff(tofT); Inf];
at = @(q) tof_at(q, tofT, tofX, gapAfter, MAX_GAP);
for i = (h + 1):2:(n - h)
    if t(i + h) - t(i - h) > 2 * H + 0.05
        continue   % samples were lost here
    end
    d = at(t(i) + H) - 2 * at(t(i)) + at(t(i) - H);
    if isnan(d)
        continue
    end
    c.t(end + 1, 1) = t(i);
    c.err_mm(end + 1, 1) = 1000 * (d - sum(weight .* a(i - h:i + h)));
end
if numel(c.err_mm) < 20
    return
end
c.err_mm = c.err_mm - median(c.err_mm);
c.max_mm = max(abs(c.err_mm));
s = sort(abs(c.err_mm));
c.p95_mm = s(max(1, round(0.95 * numel(s))));
end

function x = tof_at(q, t, x0, gapAfter, maxGap)
x = NaN;
i = find(t <= q, 1, 'last');
if isempty(i) || i == numel(t) || gapAfter(i) > maxGap
    return
end
x = x0(i) + (q - t(i)) / (t(i + 1) - t(i)) * (x0(i + 1) - x0(i));
end
