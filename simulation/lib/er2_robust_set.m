function rob = er2_robust_set(m2, D)
% Perturbed copies of the design model, one per row of D.ROB_SET.
n = size(D.ROB_SET, 1);
rob = cell(n, 1);
for r = 1:n
    f = D.ROB_SET(r, :);
    mm = m2;
    mm.wn = m2.wn * f(1); mm.zeta = m2.zeta * f(2); mm.L = m2.L * f(3); mm.K = m2.K * f(4);
    rob{r} = mm;
end
end
