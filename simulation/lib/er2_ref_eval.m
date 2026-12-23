function [r, rd, rdd] = er2_ref_eval(kt, kq, t)
% Quintic rest-to-rest interpolation through the knots (kt, kq). A repeated knot
% time gives a step.
nk = numel(kt);
k = find(kt <= t, 1, 'last');
if isempty(k)
    r = kq(1, :)'; rd = zeros(5, 1); rdd = zeros(5, 1);
    return
end
if k >= nk
    r = kq(nk, :)'; rd = zeros(5, 1); rdd = zeros(5, 1);
    return
end
T = kt(k + 1) - kt(k);
s = (t - kt(k)) / T;
dq = (kq(k + 1, :) - kq(k, :))';
r = kq(k, :)' + dq * (10 * s^3 - 15 * s^4 + 6 * s^5);
rd = dq / T * (30 * s^2 - 60 * s^3 + 30 * s^4);
rdd = dq / T^2 * (60 * s - 180 * s^2 + 120 * s^3);
end
