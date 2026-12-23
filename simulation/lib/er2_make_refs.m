function refs = er2_make_refs(sc, adv, Ts)
% References at the controller samples. RA, RDA, RDDA are advanced by adv(i) so
% the feedforward leads the loop delay.
N = round(sc.Tend / Ts);
refs.R = zeros(N + 1, 5); refs.RA = zeros(N + 1, 5);
refs.RDA = zeros(N + 1, 5); refs.RDDA = zeros(N + 1, 5);
for k = 0:N
    t = k * Ts;
    r = er2_ref_eval(sc.kt, sc.kq, t);
    refs.R(k + 1, :) = r';
    for i = 1:5
        [ra, rda, rdda] = er2_ref_eval(sc.kt, sc.kq, t + adv(i));
        refs.RA(k + 1, i) = ra(i);
        refs.RDA(k + 1, i) = rda(i);
        refs.RDDA(k + 1, i) = rdda(i);
    end
end
end
