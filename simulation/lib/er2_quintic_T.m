function T = er2_quintic_T(dq, R, frac)
% Shortest move time (0.1 s grid, at least 0.8 s) that keeps every joint's peak
% quintic speed below frac*R.
T = max(1.875 * abs(dq(:)) ./ (frac * R(:)));
T = ceil(T * 10 - 1e-9) / 10;
T = max(T, 0.8);
end
