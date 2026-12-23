function p = er2_polyadd(a, b)
% Add polynomials of different length (descending powers).
a = a(:)'; b = b(:)';
n = max(numel(a), numel(b));
p = [zeros(1, n - numel(a)), a] + [zeros(1, n - numel(b)), b];
end
