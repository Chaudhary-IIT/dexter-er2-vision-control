function f = er2_fitpct(y, yh)
% Normalised fit in percent (100 = perfect).
f = 100 * (1 - norm(y(:) - yh(:)) / norm(y(:) - mean(y(:))));
end
