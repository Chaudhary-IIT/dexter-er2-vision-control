function X = er2_corr_features(P, kind, x0)
% Regressors of the correction map: constant, plane in y, or plane in x and y.
one = ones(size(P, 1), 1);
switch kind
    case 'const', X = one;
    case 'y',     X = [one, P(:, 2) / 50];
    case 'xy',    X = [one, (P(:, 1) - x0) / 50, P(:, 2) / 50];
end
end
