function yh = er2_model_predict(name, m, t, st, sd)
% Output of an identified model for a step sequence.
switch name
    case 'M0'
        yh = m.K * er2_basis_matrix(0, t, st, sd, m.L, 0);
    case 'M1'
        yh = m.K * er2_basis_matrix(1, t, st, sd, m.L, m.tau);
    otherwise
        yh = m.K * er2_basis_matrix(2, t, st, sd, m.L, [m.wn, m.zeta]);
end
yh = yh(:);
end
