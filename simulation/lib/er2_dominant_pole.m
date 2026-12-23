function [z, wn, zeta] = er2_dominant_pole(poles, Ts)
% Slowest closed-loop pole (delay poles at z = 0 ignored) and its s-plane equivalent.
p = poles(abs(poles) > 1e-6);
[~, k] = max(abs(p));
z = p(k);
s = log(z) / Ts;
wn = abs(s);
if wn > 0, zeta = -real(s) / wn; else, zeta = 1; end
end
