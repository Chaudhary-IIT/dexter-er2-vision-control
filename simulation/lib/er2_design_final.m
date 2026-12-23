function [best, table] = er2_design_final(P, m2, Tf, D)
% Sweep Kd, maximise Ki for each one, keep the largest Ki whose command noise
% stays inside the budget. best = [Kd Kp Ki sigma_u].
Ts = P.Ts;
[ng, dg] = er2_c2d_delay(m2, Ts);
table = zeros(0, 4);
for Kd = D.KD_GRID
    b = er2_design_pid(m2, Ts, Tf, Kd, D);
    if isempty(b), continue; end
    [nc, dc] = er2_ctrl_tf(b(1), b(2), Tf, Ts, Kd);
    sg = er2_noise_sigma(P, ng, dg, nc, dc);
    table(end + 1, :) = [Kd, b(1), b(2), sg];
end
best = [];
for r = 1:size(table, 1)
    if table(r, 4) <= D.NOISE_BUDGET && (isempty(best) || table(r, 3) > best(3))
        best = table(r, :);
    end
end
end
