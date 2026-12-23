function study_robustness(P, ctrl, out)
% Fixed tuning, changed plant: heavier links, weak supply, slow radio link, ...
fprintf('parameter variations\n');
S3 = er2_scenarios(P, 'S3');
cases = {'V0 nominal',                      struct()
         'V1 heavier links: tau_m x1.5',    struct('taum', P.taum * 1.5)
         'V2 low supply: slew speed x0.7',  struct('wnl', P.wnl * 0.7)
         'V3 ZigBee latency: L = 60 ms',    struct('L', 0.060)
         'V4 gravity x1.5',                 struct('Gf', P.Gf * 1.5)
         'V5 servo deadband 0.5 deg',       struct('db', 0.5)
         'V6 joint coupling x2',            struct('Kc', P.Kc * 2.0)
         'V7 combined worst case',          er2_worst_case(P)};
rows = cell(0, 13);
for n = 1:size(cases, 1)
    m = er2_metrics(P, S3, er2_simulate(P, ctrl.final, S3, cases{n, 2}));
    rows(end + 1, :) = [cases(n, 1), num2cell([m.joint.rms_track]), num2cell([m.joint.max_track]), ...
        {m.ee_rms, m.ee_max}];
end
er2_write_csv(fullfile(out.tables, 'T9_parameter_variation_S3.csv'), {'case', 'rms_J1', 'rms_J2', 'rms_J3', ...
    'rms_J4', 'rms_J5', 'max_J1', 'max_J2', 'max_J3', 'max_J4', 'max_J5', 'ee_rms_mm', 'ee_max_mm'}, rows);

if out.plots
    [col, ~] = er2_plot_style();
    ee = cell2mat(rows(:, 12:13)); n = size(cases, 1);
    fig = figure('Position', [50 50 760 300]);
    barh(ee(:, 1), 0.55, 'FaceColor', col(1, :), 'EdgeColor', 'none'); hold on;
    plot(ee(:, 2), 1:n, 'd', 'Color', col(2, :), 'MarkerFaceColor', col(2, :));
    set(gca, 'YTick', 1:n, 'YTickLabel', cases(:, 1), 'YDir', 'reverse', 'TickLabelInterpreter', 'none');
    xlabel('S3 tool-tip tracking error (mm), fixed final controller');
    legend({'RMS', 'max'}, 'Box', 'off');
    er2_savefig(fig, fullfile(out.figures, 'F12_parameter_variation.png'));
end
end
