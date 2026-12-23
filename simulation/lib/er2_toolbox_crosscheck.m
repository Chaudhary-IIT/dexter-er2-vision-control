function rows = er2_toolbox_crosscheck(P, C, models, mine)
% Same margins and poles from the Control System Toolbox (c2d, margin,
% getPeakGain, pole) next to the values of er2_loop_analysis.
Ts = C.Ts;
z = tf('z', Ts);
rows = cell(5, 9);
for i = 1:5
    m = models{i};
    G = tf(m.K * m.wn ^ 2, [1, 2 * m.zeta * m.wn, m.wn ^ 2], 'InputDelay', m.L);
    Gd = c2d(G, Ts, 'zoh');
    a = C.Tf(i) / (C.Tf(i) + Ts);
    F = (1 - a) * z / (z - a);
    Cd = F * (C.Kp(i) + C.Ki(i) * Ts / (z - 1) + C.Kd(i) * (z - 1) / (Ts * z));
    Lz = absorbDelay(Cd * Gd);
    [Gm, Pm] = margin(Lz);
    Ms = getPeakGain(feedback(1, Lz));
    rho = max(abs(pole(feedback(Lz, 1))));
    rows(i, :) = {P.names{i}, mine(i).PM, Pm, mine(i).GM, 20 * log10(Gm), mine(i).Ms, Ms, mine(i).rho, rho};
end
end
