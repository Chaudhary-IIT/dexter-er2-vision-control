function [res, st, sd] = er2_fit_models(t, u, y)
% Fit M0 (gain + delay), M1 (FOPDT) and M2 (SOPDT) to step data. Coarse then
% fine grid over the nonlinear parameters, K by least squares at every point.
t = t(:); u = u(:); y = y(:);
du = diff(u);
idx = find(abs(du) > 0);
st = t(idx + 1);
sd = du(idx);

% M0
Lg = (0:150) * 0.001;
[sse, b] = grid_search(0, t, y, st, sd, Lg, 0);
res.M0 = struct('K', b{1}, 'L', b{2}, 'sse', sse, 'p', 2);

% M1
Lg = (0:37) * 0.004;
tg = 0.005 + (0:59)' * 0.005;
[~, b] = grid_search(1, t, y, st, sd, Lg, tg);
Lg2 = max(b{2} + (-4:4) * 0.001, 0);
tg2 = max(b{3}(1) + (-10:10)' * 0.0005, 0.001);
[sse, b] = grid_search(1, t, y, st, sd, Lg2, tg2);
res.M1 = struct('K', b{1}, 'L', b{2}, 'tau', b{3}(1), 'sse', sse, 'p', 3);

% M2
wg = 5 + (0:55)' * 1.0;
zg = 0.10 + (0:42)' * 0.02;
PAR = [repelem(wg, numel(zg)), repmat(zg, numel(wg), 1)];
[~, b] = grid_search(2, t, y, st, sd, Lg, PAR);
Lg2 = max(b{2} + (-4:4) * 0.001, 0);
wg2 = b{3}(1) + (-10:10)' * 0.1;
zg2 = min(max(b{3}(2) + (-4:4)' * 0.005, 0.05), 0.98);
PAR = [repelem(wg2, numel(zg2)), repmat(zg2, numel(wg2), 1)];
[sse, b] = grid_search(2, t, y, st, sd, Lg2, PAR);
res.M2 = struct('K', b{1}, 'L', b{2}, 'wn', b{3}(1), 'zeta', b{3}(2), 'sse', sse, 'p', 4);
end

function [best_sse, best] = grid_search(model, t, y, st, sd, Lg, PAR)
best_sse = inf; best = {};
for L = Lg
    PHI = er2_basis_matrix(model, t, st, sd, L, PAR);
    K = (PHI * y) ./ sum(PHI .* PHI, 2);
    sse = sum((y' - K .* PHI) .^ 2, 2);
    [m, i] = min(sse);
    if m < best_sse
        best_sse = m;
        best = {K(i), L, PAR(i, :)};
    end
end
end
