function study_simulink(P, ctrl, out)
% Run the same references, loads and noise through er2_simulate and through a
% Simulink model built from native blocks, and compare joint by joint.
if er2_is_octave() || ~license('test', 'simulink')
    fprintf('Simulink not available, comparison skipped\n');
    return
end
fprintf('Simulink comparison\n');
C = ctrl.final;
mdl = er2_build_simulink(P, C, 'ER2_FiveJoint');
rows = cell(0, 9);
for name = {'S2', 'S3'}
    sc = er2_scenarios(P, name{1});
    N = round(sc.Tend / P.Ts);
    refs = er2_make_refs(sc, C.adv, P.Ts);
    dist = er2_make_dist(sc, P, P.h);
    noise = P.sig_n * reshape(er2_lcg_randn(sc.seed, (N + 1) * 5), 5, N + 1)';
    a = er2_simulate(P, C, sc, [], refs, dist, noise);
    b = er2_run_simulink(mdl, P, C, sc, refs, dist, noise);
    n = size(b.theta, 1);
    for i = 1:5
        dth = a.theta(1:n, i) - b.theta(:, i);
        dv = a.v(1:n, i) - b.v(:, i);
        ea = a.r(1:n, i) - a.theta(1:n, i);
        eb = b.r(:, i) - b.theta(:, i);
        rows(end + 1, :) = {sc.name, P.names{i}, max(abs(dth)), sqrt(mean(dth .^ 2)), max(abs(dv)), ...
            sqrt(mean(ea .^ 2)), sqrt(mean(eb .^ 2)), max(abs(ea)), max(abs(eb))};
    end
    if out.plots && strcmp(name{1}, 'S2')
        col = er2_plot_style();
        fig = figure('Position', [50 50 420 520]);
        for i = 1:5
            subplot(5, 1, i); hold on;
            plot(a.t, a.theta(:, i), 'Color', col(1, :));
            plot(b.t, b.theta(:, i), '--', 'Color', col(2, :));
            ylabel(sprintf('J%d (deg)', i));
            if i == 1, title('S2: MATLAB (solid) vs Simulink (dashed)'); end
        end
        xlabel('time (s)');
        er2_savefig(fig, fullfile(out.figures, 'F14_matlab_vs_simulink.png'));
    end
end
er2_write_csv(fullfile(out.tables, 'T11_matlab_vs_simulink.csv'), {'scenario', 'joint', 'max_abs_dtheta_deg', ...
    'rms_dtheta_deg', 'max_abs_dcommand_deg', 'rms_err_matlab_deg', 'rms_err_simulink_deg', ...
    'max_err_matlab_deg', 'max_err_simulink_deg'}, rows);
fprintf('  largest joint-angle difference %.3g deg\n', max(cell2mat(rows(:, 3))));
end
