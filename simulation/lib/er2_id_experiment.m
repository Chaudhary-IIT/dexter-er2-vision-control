function [t, u, y] = er2_id_experiment(P, i, amp, seed)
% 0, +amp, 0, -amp, 0 step test on joint i, logged at 100 Hz for 5 s.
f = @(t) cmd(t, i, amp);
[t, U, Y] = er2_simulate_openloop(P, f, 5.0, 0.01, seed);
u = U(:, i); y = Y(:, i);
end

function u = cmd(t, i, amp)
u = zeros(5, 1);
if t >= 0.2 && t < 1.4
    u(i) = amp;
elseif t >= 2.6 && t < 3.8
    u(i) = -amp;
end
end
