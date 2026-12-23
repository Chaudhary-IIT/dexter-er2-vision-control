function D = er2_make_dist(sc, P, h)
% Load disturbance at the plant rate (deg/s): load steps plus carried payload.
Nf = round(sc.Tend / h);
D = zeros(Nf + 1, 5);
d2r = pi / 180;
for j = 0:Nf
    t = j * h;
    d = zeros(5, 1);
    for n = 1:numel(sc.steps)
        if sc.steps(n).ton <= t && t < sc.steps(n).toff
            d = d + P.wnl .* sc.steps(n).frac(:);
        end
    end
    for n = 1:size(sc.payload, 1)
        if sc.payload(n, 1) <= t && t < sc.payload(n, 2)
            r = er2_ref_eval(sc.kt, sc.kq, t);
            d = d + P.wnl .* (P.Gp * sin((P.S * r) * d2r));
        end
    end
    D(j + 1, :) = d';
end
end
