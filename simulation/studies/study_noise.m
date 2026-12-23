function study_noise(P, ctrl, out)
% Sensor noise from zero to four times nominal, with and without the filter.
fprintf('noise sweep\n');
S2 = er2_scenarios(P, 'S2');
N = round(S2.Tend / P.Ts);
unit = reshape(er2_lcg_randn(S2.seed, (N + 1) * 5), 5, N + 1)';
rows = cell(0, 7);
for f = [0 1 2 4]
    for lab = {'final', 'no filter'}
        C = ctrl.final;
        if strcmp(lab{1}, 'no filter'), C.Tf = zeros(5, 1); end
        o = er2_simulate(P, C, S2, [], [], [], f * P.sig_n * unit);
        m = er2_metrics(P, S2, o);
        hold_ = o.t >= S2.tmove(2) + 1 & o.t < S2.tdist;
        rows(end + 1, :) = {f * P.sig_n, lab{1}, mean([m.joint.final_err]), mean(std(o.theta(hold_, :), 1)), ...
            mean(std(o.v(hold_, :), 1)), mean([m.joint.chg_rate]), mean([m.joint.rms_track])};
    end
end
er2_write_csv(fullfile(out.tables, 'T8_noise_sweep.csv'), {'sigma_n_deg', 'controller', 'mean_final_err_deg', ...
    'angle_std_hold_deg', 'cmd_std_hold_deg', 'cmd_changes_per_s', 'mean_rms_track_deg'}, rows);
end
