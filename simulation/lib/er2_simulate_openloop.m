function [t, U, Y] = er2_simulate_openloop(P, ucmd, Tend, Tlog, seed)
% Open-loop experiment on the virtual arm. ucmd: t -> 5x1 command (deg).
h = P.h;
M = round(Tlog / h);
N = round(Tend / Tlog);
Nf = N * M;
nL = round(P.L / h);
P.Gg = diag(P.wnl) * P.Gf;
noise = P.sig_n * reshape(er2_lcg_randn(seed, (N + 1) * 5), 5, N + 1)';

th = zeros(5, 1); om = zeros(5, 1); uhold = zeros(5, 1);
uhist = zeros(Nf + 1, 5);
t = (0:N)' * Tlog;
Y = zeros(N + 1, 5); U = zeros(N + 1, 5);
for j = 0:Nf
    if mod(j, M) == 0
        k = j / M + 1;
        Y(k, :) = (P.qy * round((th + noise(k, :)') / P.qy))';
        uhold = P.qu * round(ucmd((k - 1) * Tlog) / P.qu);
        U(k, :) = uhold';
    end
    if j == Nf, break; end
    uhist(j + 1, :) = uhold';
    if j >= nL, ud = uhist(j - nL + 1, :)'; else, ud = zeros(5, 1); end
    [th, om] = er2_servo_step(th, om, ud, zeros(5, 1), P, h);
end
end
