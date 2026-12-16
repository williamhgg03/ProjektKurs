function [f, amp] = position_spectrum(t, x)
%POSITION_SPECTRUM One-sided amplitude spectrum of an unevenly sampled signal.
%   [f, amp] = POSITION_SPECTRUM(t, x) resamples x(t) to 50 Hz, removes a
%   straight-line trend and applies a Hann window. amp is in the unit of x:
%   a sine of amplitude A shows a peak of about A at its frequency f (Hz).

fs = 50;
f = [];
amp = [];
[t, i] = unique(t);
x = x(i);
if numel(t) < 2 * fs
    return
end
tg = (t(1):1/fs:t(end))';
xg = detrend(interp1(t, x, tg));
n = numel(xg);
w = 0.5 - 0.5 * cos(2 * pi * (0:n-1)' / (n - 1));
X = fft(xg .* w);
half = 1:floor(n / 2) + 1;
f = (half' - 1) * fs / n;
amp = 2 * abs(X(half)) / sum(w);
end
