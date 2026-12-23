function study_sampling(P, ctrl, out)
% Same gains at 10, 20, 40 and 60 ms sample time.
fprintf('sampling time\n');
S3 = er2_scenarios(P, 'S3');
Ts = [0.010 0.020 0.040 0.060];
rows = cell(0, 8); PM = zeros(4, 5); Ms = zeros(4, 5); tip = zeros(4, 1);
for n = 1:4
    C = ctrl.final; C.Ts = Ts(n);
    m = er2_metrics(P, S3, er2_simulate(P, C, S3));
    for i = 1:5
        an = er2_analyse_joint(er2_joint_gains(ctrl.final, i), ctrl.M2{i}, Ts(n));
        PM(n, i) = an.PM; Ms(n, i) = an.Ms;
        rows(end + 1, :) = {Ts(n) * 1000, P.names{i}, an.PM, an.GM, an.Ms, an.rho, ...
            m.joint(i).rms_track, m.joint(i).max_track};
    end
    rows(end + 1, :) = {Ts(n) * 1000, 'end-effector', '', '', '', '', m.ee_rms, m.ee_max};
    tip(n) = m.ee_rms;
end
er2_write_csv(fullfile(out.tables, 'T10_sampling_time.csv'), {'Ts_ms', 'joint', 'PM_deg', 'GM_dB', 'Ms', ...
    'max_pole_radius', 'S3_rms_deg', 'S3_max_deg'}, rows);

if out.plots
    er2_plot_style();
    fig = figure('Position', [50 50 760 260]);
    subplot(1, 3, 1); plot(Ts * 1000, PM, 'o-', 'MarkerSize', 4);
    ylabel('phase margin (deg)'); xlabel('T_s (ms)'); legend(P.names, 'Box', 'off', 'FontSize', 6);
    subplot(1, 3, 2); plot(Ts * 1000, Ms, 'o-', 'MarkerSize', 4); ylabel('M_s'); xlabel('T_s (ms)');
    subplot(1, 3, 3); plot(Ts * 1000, tip, 'o-', 'Color', [0.32 0.32 0.31]);
    ylabel('S3 tool-tip RMS (mm)'); xlabel('T_s (ms)');
    er2_savefig(fig, fullfile(out.figures, 'F13_sampling_time.png'));
end
end
