function test_design()
% Identification and design of the shoulder give the published gains and margins.
P = er2_params(); D = er2_design_settings();
[t, u, y] = er2_id_experiment(P, 2, 6, 1001);
m = er2_fit_models(t, u, y).M2;
m = struct('type', 'SOPDT', 'K', m.K, 'wn', m.wn, 'zeta', m.zeta, 'L', m.L);
assert(all(abs([m.K, m.L, m.wn, m.zeta] - [1.0908 0.029 16.9 0.43]) < 1e-4));

g = er2_design_final(P, m, P.Ts, D);
assert(all(abs(g(1:3) - [0.0075 0.12 3.7]) < 1e-9));
an = er2_analyse_joint([g(2) g(3) g(1) P.Ts], m, P.Ts);
assert(an.Ms <= D.MS_MAX && an.PM >= D.PM_MIN && an.rho < 1);
for r = er2_robust_set(m, D)'
    ar = er2_analyse_joint([g(2) g(3) g(1) P.Ts], r{1}, P.Ts);
    assert(ar.Ms <= D.MS_ROB && ar.rho < 1);
end
end
