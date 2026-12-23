function M = er2_fit_corr(D)
% Fit the task-space correction map from the taught points.
%   D  n x 6: [x y z ox oy oz], aiming at p + o really reached p (mm)
%
% Horizontal offset: ridge fit of a constant, a plane in y or a plane in x and
% y; leave-one-out error picks the model. Height offset: mean.
if nargin < 1
    Q = load('er2_corr_points.mat');
    D = Q.D;
end
n = size(D, 1);
kinds = {'const', 'y', 'xy'};
if n < 3, kinds = kinds(1); elseif n < 6, kinds = kinds(1:2); end
M.x0 = mean(D(:, 1));

loo = inf(1, numel(kinds));
if n >= 4
    for q = 1:numel(kinds)
        e = zeros(n, 1);
        for i = 1:n
            k = setdiff(1:n, i);
            W = ridge_fit(D(k, :), kinds{q}, M.x0);
            e(i) = norm(er2_corr_features(D(i, 1:3), kinds{q}, M.x0) * W - D(i, 4:5));
        end
        loo(q) = mean(e);
    end
end
[~, best] = min(loo);
M.kind = kinds{best};
M.Wxy = ridge_fit(D, M.kind, M.x0);
M.wz = mean(D(:, 6));
M.n = n; M.kinds = kinds; M.loo_xy = loo;

fprintf('Correction map from %d points: ''%s''\n', n, M.kind);
for q = 1:numel(kinds), fprintf('  %-6s leave-one-out %.1f mm\n', kinds{q}, loo(q)); end
fprintf('  height offset %+.1f mm (spread %.1f mm)\n', M.wz, std(D(:, 6)));
end

function W = ridge_fit(D, kind, x0)
X = er2_corr_features(D(:, 1:3), kind, x0);
R = 0.5 * eye(size(X, 2)); R(1, 1) = 0;
W = (X' * X + R) \ (X' * D(:, 4:5));
end
