function sg = er2_noise_sigma(P, ng, dg, nc, dc)
% Std of the command caused by angle noise and quantisation, through C/(1+CG).
sy = sqrt(P.sig_n ^ 2 + P.qy ^ 2 / 12);
Om = linspace(1e-5, pi, 2001);
zz = exp(1i * Om);
Cw = polyval(nc, zz) ./ polyval(dc, zz);
Gw = polyval(ng, zz) ./ polyval(dg, zz);
T = Cw ./ (1 + Cw .* Gw);
y2 = abs(T) .^ 2;
integ = sum((y2(2:end) + y2(1:end - 1)) * 0.5 .* (Om(2:end) - Om(1:end - 1)));
sg = sy * sqrt(integ / pi);
end
