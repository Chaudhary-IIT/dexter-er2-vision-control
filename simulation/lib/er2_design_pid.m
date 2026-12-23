function best = er2_design_pid(model, Ts, Tf, Kd, D)
% For given Kd and Tf, find [Kp Ki] with the largest Ki such that
%   Ms <= MS_MAX and PM >= PM_MIN on the nominal model,
%   Ms <= MS_ROB on every perturbed model.
% Largest Ki = smallest integrated error after a load step (IE = d/Ki).
[ng, dg] = er2_c2d_delay(model, Ts);
rob = er2_robust_set(model, D);
nr = numel(rob);
robn = cell(nr, 1); robd = cell(nr, 1);
for r = 1:nr
    [robn{r}, robd{r}] = er2_c2d_delay(rob{r}, Ts);
end
w = 10 .^ linspace(-2, log10(pi / Ts), 600);
zz = exp(1i * w * Ts);
Gn = polyval(ng, zz) ./ polyval(dg, zz);
Gr = cell(nr, 1);
for r = 1:nr, Gr{r} = polyval(robn{r}, zz) ./ polyval(robd{r}, zz); end
a = Tf / (Tf + Ts);
F = (1 - a) * zz ./ (zz - a);
Kig = D.KI_GRID(:);
best = [];
for Kp = D.KP_GRID
    Cw = F .* (Kp + Kig * Ts ./ (zz - 1) + Kd * (zz - 1) ./ (Ts * zz));
    Msn = max(abs(1 ./ (1 + Cw .* Gn)), [], 2);
    ok = Msn <= D.MS_MAX;
    for r = 1:nr
        ok = ok & (max(abs(1 ./ (1 + Cw .* Gr{r})), [], 2) <= D.MS_ROB);
    end
    idx = find(ok);
    for ii = numel(idx):-1:1
        Ki = Kig(idx(ii));
        if ~isempty(best) && Ki <= best(2), break; end
        [nc, dc] = er2_ctrl_tf(Kp, Ki, Tf, Ts, Kd);
        an = er2_loop_analysis(ng, dg, nc, dc, Ts, 1500);
        if an.rho >= 1 || an.PM < D.PM_MIN, continue; end
        rob_ok = true;
        for r = 1:nr
            cl = er2_polyadd(conv(dc, robd{r}), conv(nc, robn{r}));
            if max(abs(roots(cl))) >= 1, rob_ok = false; break; end
        end
        if ~rob_ok, continue; end
        best = [Kp, Ki];
        break
    end
end
end
