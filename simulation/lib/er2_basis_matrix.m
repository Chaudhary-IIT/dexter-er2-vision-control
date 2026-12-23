function PHI = er2_basis_matrix(model, t, st, sd, L, PAR)
% Unit-gain step response of model 0 (delay), 1 (FOPDT) or 2 (SOPDT), one row
% per parameter set in PAR. st, sd: step times and sizes.
npar = size(PAR, 1);
N = numel(t);
PHI = zeros(npar, N);
for j = 1:numel(st)
    tt = t(:)' - st(j) - L;
    ttp = max(tt, 0);
    switch model
        case 0
            s = ones(npar, N);
        case 1
            s = 1 - exp(-ttp ./ PAR(:, 1));
        otherwise
            W = PAR(:, 1); Z = PAR(:, 2);
            wd = W .* sqrt(1 - Z .* Z);
            s = 1 - exp(-Z .* W .* ttp) .* (cos(wd .* ttp) + Z ./ sqrt(1 - Z .* Z) .* sin(wd .* ttp));
    end
    s(:, tt < 0) = 0;
    PHI = PHI + sd(j) * s;
end
end
