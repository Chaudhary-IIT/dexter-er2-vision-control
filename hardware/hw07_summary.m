% Same metrics for every closed-loop run in hw_results, and the measured shoulder
% response next to a simulation with the identified model, gear play, 1 deg
% commands and camera noise.
R = 'hw_results';
tb = [0 1.5 5.5 9.5 13.5];
f = dir(fullfile(R, 'cl_*.mat'));
rows = {};
for i = 1:numel(f)
    S = load(fullfile(R, f(i).name)); L = S.LOG;
    m = step_metrics(L.t, L.r, L.y, tb);
    rows(end + 1, :) = {erase(f(i).name, {'cl_', '.mat'}), sum(~L.ok), m.overshoot, m.ess_mean, m.ess_max, m.iae};
end
T = cell2table(rows, 'VariableNames', {'run', 'lost', 'max_overshoot_deg', 'mean_abs_ess_deg', 'max_abs_ess_deg', 'IAE_deg_s'});
disp(T);
writetable(T, fullfile(R, 'HW_T4_closed_loop_summary.csv'));

G = load('er2_hw_gains.mat'); g = G.G([G.G.ch] == 2);
A = readmatrix(fullfile(R, 'static_ch2.csv')); c = polyfit(A(:, 1), A(:, 2), 1);
mdl = struct('K', c(1), 'L', g.mdl.L, 'tau', g.mdl.tau, 'play', 5.7);
figure('Name', 'Simulation vs hardware', 'Position', [50 50 1300 450]);
runs = {'cl_final_steps_ch2.mat', g.mdl.K, false; 'cl_final2_steps_ch2.mat', c(1), true};
for k = 1:2
    S = load(fullfile(R, runs{k, 1})); L = S.LOG;
    P = simulate_loop(mdl, g.D.final, runs{k, 2}, runs{k, 3}, G.Ts);
    subplot(1, 2, k);
    plot(L.t, L.r, 'k--', P.t, P.y, '-', L.t, L.y, '.-'); grid on;
    xlabel('t (s)'); ylabel('shoulder (deg)');
    legend('reference', 'simulation', 'hardware', 'Location', 'southwest');
    title(sprintf('Final v%d', k));
end
exportgraphics(gcf, fullfile(R, 'HW_sim_vs_hw.png'), 'Resolution', 200);

function m = step_metrics(t, r, y, tb)
os = []; ess = []; iae = 0;
for j = 1:size(y, 2)
    for i = 2:4
        in = t >= tb(i) & t < tb(i + 1);
        tt = t(in) - tb(i); yy = y(in, j); rr = r(in, j);
        from = r(find(t < tb(i), 1, 'last'), j); to = rr(end);
        os(end + 1) = max(0, max((yy - to) * sign(to - from)));
        ess(end + 1) = abs(mean(to - yy(tt > tt(end) - 1)));
        iae = iae + trapz(tt, abs(rr - yy));
    end
end
m = struct('overshoot', max(os), 'ess_mean', mean(ess), 'ess_max', max(ess), 'iae', iae);
end

function P = simulate_loop(mdl, c, Kff, freeze, Ts)
% shoulder loop at 2 ms: delay, first-order lag, then gear play
dt = 0.002; T = 13.5;
n = round(T / dt); delay = round(mdl.L / dt); sub = round(Ts / dt); N = floor(T / Ts);
tb = [0 1.5 5.5 9.5]; level = [0 20 -20 0];
rs = RandStream('mt19937ar', 'Seed', 1);
buf = zeros(n + delay + 2, 1);
s = 0; yb = 0; x = 0; v_old = 0; r_old = 0; tchg = -Inf; u = 0; k = 0;
P.t = zeros(N, 1); P.r = P.t; P.y = P.t;
for i = 0:n - 1
    t = i * dt;
    if mod(i, sub) == 0 && k < N
        k = k + 1;
        r = level(find(t >= tb - 1e-9, 1, 'last'));
        y = yb + 0.15 * randn(rs);
        e = r - y; eI = e * (abs(e) >= 0.5);
        if r ~= r_old, tchg = t; end
        r_old = r;
        if freeze && t - tchg < 0.5, eI = 0; end
        w = r / Kff + c.Kp * e + x;
        v = v_old + min(max(w - v_old, -9), 9);
        x = x + Ts * c.Ki * eI + 0.5 * (v - w);
        v_old = v; u = round(v);
        P.t(k) = t; P.r(k) = r; P.y(k) = y;
    end
    buf(i + 1 + delay) = u;
    s = s + dt / mdl.tau * (mdl.K * buf(i + 1) - s);
    yb = min(max(yb, s - mdl.play / 2), s + mdl.play / 2);
end
end
