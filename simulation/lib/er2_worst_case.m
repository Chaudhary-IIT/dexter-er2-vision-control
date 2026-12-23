function s = er2_worst_case(P)
% Combined plant change used for the worst-case runs.
s = struct('taum', P.taum * 1.3, 'wnl', P.wnl * 0.8, 'L', 0.050, 'Gf', P.Gf * 1.3, 'db', 0.4, 'Kc', P.Kc * 1.5);
end
