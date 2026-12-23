function an = er2_loop_analysis(num_g, den_g, num_c, den_c, Ts, nw)
% Margins, sensitivity peak, delay margin and closed-loop poles of L = C*G.
if nargin < 6, nw = 4000; end
w = 10 .^ linspace(-2, log10(pi / Ts), nw);
zz = exp(1i * w * Ts);
Lw = polyval(num_c, zz) .* polyval(num_g, zz) ./ (polyval(den_c, zz) .* polyval(den_g, zz));
mag = abs(Lw);
ph = unwrap(angle(Lw)) * 180 / pi;
Ms = max(abs(1 ./ (1 + Lw)));
lm = log(mag);
PM = inf; wc = NaN;
for i = 1:nw - 1
    if lm(i) >= 0 && lm(i + 1) < 0
        f = lm(i) / (lm(i) - lm(i + 1));
        lw = log(w(i)) + f * (log(w(i + 1)) - log(w(i)));
        phc = ph(i) + f * (ph(i + 1) - ph(i));
        pm = mod(phc + 180, 360);
        if pm > 180, pm = pm - 360; end
        if pm < PM
            PM = pm; wc = exp(lw);
        end
    end
end
GM = inf; wg = NaN;
for i = 1:nw - 1
    c0 = floor((ph(i) + 180) / 360);
    c1 = floor((ph(i + 1) + 180) / 360);
    if c0 ~= c1
        target = 360 * max(c0, c1) - 180;
        f = (target - ph(i)) / (ph(i + 1) - ph(i));
        lmag = lm(i) + f * (lm(i + 1) - lm(i));
        gm = -20 * lmag / log(10);
        if gm < GM
            GM = gm; wg = exp(log(w(i)) + f * (log(w(i + 1)) - log(w(i))));
        end
    end
end
if isfinite(wc), Dm = (PM * pi / 180) / wc; else, Dm = inf; end
cl = er2_polyadd(conv(den_c, den_g), conv(num_c, num_g));
poles = roots(cl);
an = struct('PM', PM, 'wc', wc, 'GM', GM, 'wg', wg, 'Ms', Ms, 'Dm', Dm, ...
    'poles', poles, 'rho', max(abs(poles)), 'w', w, 'L', Lw, 'mag', mag, 'ph', ph);
end
