function [Kp, Ki] = er2_design_initial(P, m1)
% SIMC PI (Skogestad 2003) on the FOPDT model with tau_c = theta.
Ts = P.Ts;
th = m1.L + Ts / 2;
tc = th;
Kc = m1.tau / (m1.K * (tc + th));
tI = min(m1.tau, 4 * (tc + th));
Kp = Kc;
Ki = Kc / tI;
end
