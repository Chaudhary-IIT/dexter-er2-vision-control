function study_ablation(P, D, ctrl, out)
% Switch the controller provisions off one at a time.
fprintf('ablation\n');
S2 = er2_scenarios(P, 'S2'); S3 = er2_scenarios(P, 'S3'); S4 = er2_scenarios(P, 'S4');
z5 = zeros(5, 1);
cases = {'A0 final (all provisions)',  struct()
         'A1 no measurement filter',   struct('Tf', z5)
         'A2 no derivative',           struct('Kd', z5)
         'A3 no integral action',      struct('Ki', z5)
         'A4 no anti-windup',          struct('Tt', inf(5, 1))
         'A5 no command rate limit',   struct('R', inf(5, 1))
         'A6 no feedforward',          struct('useFF', 0)
         'A7 static feedforward only', struct('c1', z5, 'c2', z5, 'adv', z5)};
worst = er2_worst_case(P);

rows = cell(0, 14);
for n = 1:size(cases, 1)
    C = override(ctrl.final, cases{n, 2});
    o2 = er2_simulate(P, C, S2); m2 = er2_metrics(P, S2, o2); J = m2.joint;
    o3 = er2_simulate(P, C, S3); m3 = er2_metrics(P, S3, o3);
    o4 = er2_simulate(P, C, S4);
    mw = er2_metrics(P, S3, er2_simulate(P, C, S3, worst));

    hold_ = o2.t >= S2.tmove(2) + 1 & o2.t < S2.tdist;
    late = o2.t >= 7;
    os = z5; ts = z5; after = z5; cstd = z5;
    for i = 1:5
        goal = S4.kq(end, i);
        os(i) = max(0, max(sign(goal) * (o4.theta(:, i) - goal))) / abs(goal) * 100;
        k = find(abs(o4.theta(:, i) - goal) > 0.25, 1, 'last');
        if ~isempty(k), ts(i) = o4.t(k) + P.Ts - 0.5; end
        after(i) = mean(abs(o2.theta(late, i) - S2.kq(end, i)));
        cstd(i) = std(o2.v(hold_, i), 1);
    end
    rows(end + 1, :) = {cases{n, 1}, mean([J.dist_peak]), mean([J.dist_rec]), mean([J.final_err]), ...
        mean(after), mean(cstd), mean([J.chg_rate]), mean([m3.joint.rms_track]), m3.ee_rms, m3.ee_max, ...
        mean(os), mean(ts), mean(o4.om_max), mw.ee_rms};
    runs(n) = struct('S2', o2, 'S3', o3, 'S4', o4);
end
er2_write_csv(fullfile(out.tables, 'T7_ablation.csv'), {'case', 'S2_mean_dist_peak_deg', ...
    'S2_mean_dist_recovery_s', 'S2_mean_final_err_deg', 'S2_mean_err_after_load_deg', ...
    'S2_mean_cmd_std_hold_deg', 'S2_cmd_changes_per_s', 'S3_mean_rms_deg', 'S3_ee_rms_mm', 'S3_ee_max_mm', ...
    'S4_mean_overshoot_pct', 'S4_mean_settle_s', 'S4_mean_peak_speed_deg_s', 'S3_worstcase_ee_rms_mm'}, rows);

rows = cell(0, 6);
for lab = {'final', 'no filter', 'no derivative'}
    for i = 1:5
        g = er2_joint_gains(ctrl.final, i);
        if strcmp(lab{1}, 'no filter'), g(4) = 0; end
        if strcmp(lab{1}, 'no derivative'), g(3) = 0; end
        [an, ng, dg, nc, dc] = er2_analyse_joint(g, ctrl.M2{i}, P.Ts);
        rows(end + 1, :) = {lab{1}, P.names{i}, an.PM, an.GM, an.Ms, er2_noise_sigma(P, ng, dg, nc, dc)};
    end
end
er2_write_csv(fullfile(out.tables, 'T7b_ablation_margins.csv'), {'case', 'joint', 'PM_deg', 'GM_dB', 'Ms', ...
    'sigma_u_noise_deg'}, rows);
if out.plots, plot_ablation(P, D, ctrl, runs, out); end
end

function C = override(C, s)
for f = fieldnames(s)', C.(f{1}) = s.(f{1}); end
end
