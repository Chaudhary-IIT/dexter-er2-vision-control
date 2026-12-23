function study_interaction(P, out)
% Relative gain array of the linearised five-joint plant at a reaching pose.
fprintf('interaction (RGA)\n');
q0 = [0; 30; 35; 45; 0];
a = P.wnl .* P.kps;
phi = P.S * q0;
Jg = diag(P.wnl) * P.Gf * diag(cos(phi * pi / 180) * pi / 180) * P.S;
rows = cell(0, 8);
for w = [0 1 4 10]
    s = 1i * w;
    G = (diag(P.taum) * s ^ 2 + (eye(5) - P.Kc) * s + diag(a) - Jg) \ diag(a);
    RGA = G .* inv(G).';
    d = real(diag(RGA));
    off = abs(RGA - diag(diag(RGA)));
    rel = abs(G - diag(diag(G))) ./ abs(diag(G));
    rows(end + 1, :) = {w, d(1), d(2), d(3), d(4), d(5), max(off(:)), max(rel(:))};
end
er2_write_csv(fullfile(out.tables, 'T2_interaction_RGA.csv'), {'omega_rad_s', 'RGA11', 'RGA22', 'RGA33', ...
    'RGA44', 'RGA55', 'max_offdiag_RGA', 'max_rel_offdiag_G'}, rows);
end
