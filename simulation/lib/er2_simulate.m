function out = er2_simulate(P, C, sc, plant, refs, dist, noise)
% Closed-loop simulation of all five joints: discrete controllers at C.Ts on
% the nonlinear plant integrated at P.h.
%   plant              struct of plant overrides, or []
%   refs, dist, noise  precomputed signals (optional, shared with Simulink)

if nargin < 4 || isempty(plant), plant = struct(); end
fn = fieldnames(plant);
for n = 1:numel(fn), P.(fn{n}) = plant.(fn{n}); end
P.Gg = diag(P.wnl) * P.Gf;

h = P.h; Ts = C.Ts;
M = round(Ts / h);
N = round(sc.Tend / Ts);
Nf = N * M;
nL = round(P.L / h);

if nargin < 5 || isempty(refs), refs = er2_make_refs(sc, C.adv, Ts); end
if nargin < 6 || isempty(dist), dist = er2_make_dist(sc, P, h); end
if nargin < 7 || isempty(noise)
    noise = P.sig_n * reshape(er2_lcg_randn(sc.seed, (N + 1) * 5), 5, N + 1)';
end

a = C.Tf ./ (C.Tf + Ts);
invTt = 1 ./ C.Tt;
dv = C.R * Ts;

th = zeros(5, 1); om = zeros(5, 1); om_max = zeros(5, 1);
ef_old = zeros(5, 1); x = zeros(5, 1); v_old = zeros(5, 1); uhold = zeros(5, 1);
uhist = zeros(Nf + 1, 5);

out.t = (0:N)' * Ts;
for f = {'theta', 'y', 'r', 'u', 'v', 'uq', 'ff', 'x', 'dterm'}
    out.(f{1}) = zeros(N + 1, 5);
end

for j = 0:Nf
    if mod(j, M) == 0
        k = j / M + 1;
        y = C.qy * round((th + noise(k, :)') / C.qy);
        ef = a .* ef_old + (1 - a) .* (refs.R(k, :)' - y);
        ff = C.useFF * (refs.RA(k, :)' + C.c1 .* refs.RDA(k, :)' + C.c2 .* refs.RDDA(k, :)') ./ C.Khat;
        dterm = C.Kd .* (ef - ef_old) / Ts;
        u = ff + C.Kp .* ef + x + dterm;
        w = v_old + min(max(u - v_old, -dv), dv);
        v = min(max(w, C.umin), C.umax);

        out.theta(k, :) = th'; out.y(k, :) = y'; out.r(k, :) = refs.R(k, :);
        out.u(k, :) = u'; out.v(k, :) = v'; out.ff(k, :) = ff';
        out.x(k, :) = x'; out.dterm(k, :) = dterm';

        x = x + Ts * (C.Ki .* ef + (v - u) .* invTt);
        ef_old = ef;
        v_old = v;
        uhold = C.qu * round(v / C.qu);
        out.uq(k, :) = uhold';
    end
    if j == Nf, break; end

    uhist(j + 1, :) = uhold';
    if j >= nL, ud = uhist(j - nL + 1, :)'; else, ud = zeros(5, 1); end
    [th, om] = er2_servo_step(th, om, ud, dist(j + 1, :)', P, h);
    om_max = max(om_max, abs(om));
end
out.om_max = om_max';
end
