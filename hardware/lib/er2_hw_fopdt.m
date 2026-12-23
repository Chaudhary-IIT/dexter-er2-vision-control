function y = er2_hw_fopdt(t, s, du, m)
% Response of c + K e^{-Ls}/(tau s + 1) to steps du(i) at times s(i), for any
% time vector t.
y = m.c * ones(size(t));
for i = 1:numel(s)
    tt = t - s(i) - m.L;
    on = tt > 0;
    if m.tau > 0
        y(on) = y(on) + m.K * du(i) * (1 - exp(-tt(on) / m.tau));
    else
        y(on) = y(on) + m.K * du(i);
    end
end
end
