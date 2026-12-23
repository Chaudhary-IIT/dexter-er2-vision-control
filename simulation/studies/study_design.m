function ctrl = study_design(P, D, id, out)
% Initial (SIMC PI) and final (constrained PID) design for every joint, with
% margins on the nominal model, the perturbed models and the true plant.
fprintf('controller design\n');
fin = zeros(5, 4); ini = zeros(5, 2); sweep = cell(5, 1);
rows = cell(0, 6);
for i = 1:5
    [fin(i, :), sweep{i}] = er2_design_final(P, id.M2{i}, P.Ts, D);
    [ini(i, 1), ini(i, 2)] = er2_design_initial(P, id.M1{i});
    for r = 1:size(sweep{i}, 1)
        s = sweep{i}(r, :);
        rows(end + 1, :) = {P.names{i}, s(1), s(2), s(3), s(4), double(s(4) <= D.NOISE_BUDGET)};
    end
end
er2_write_csv(fullfile(out.tables, 'T3_kd_selection.csv'), {'joint', 'Kd', 'Kp', 'Ki', 'sigma_u_noise_deg', ...
    'within_budget'}, rows);

ctrl.final = er2_make_controller(P, 'final', fin(:, [2 3 1]), id.M2);
ctrl.initial = er2_make_controller(P, 'initial', [ini, zeros(5, 1)], id.M2);
ctrl.M2 = id.M2;
ctrl.sweep = sweep;

wn = sqrt(P.wnl .* P.kps ./ P.taum);
zeta = 1 ./ (2 * wn .* P.taum);
rows = cell(0, 22);
for i = 1:5
    truth = struct('type', 'SOPDT', 'K', 1, 'wn', wn(i), 'zeta', zeta(i), 'L', P.L);
    rob = er2_robust_set(id.M2{i}, D);
    for lab = {'initial', 'final'}
        g = er2_joint_gains(ctrl.(lab{1}), i);
        an = er2_analyse_joint(g, id.M2{i}, P.Ts);
        at = er2_analyse_joint(g, truth, P.Ts);
        for r = 1:numel(rob), ar(r) = er2_analyse_joint(g, rob{r}, P.Ts); end
        [zd, wnd, zed] = er2_dominant_pole(an.poles, P.Ts);
        ctrl.analysis.(lab{1})(i) = an;
        rows(end + 1, :) = {P.names{i}, lab{1}, g(1), g(2), g(3), g(4), an.wc, an.PM, an.GM, an.Ms, ...
            an.Dm * 1000, an.rho, real(zd), abs(imag(zd)), wnd, zed, min([ar.PM]), max([ar.Ms]), ...
            max([ar.rho]), at.PM, at.GM, at.Ms};
    end
end
er2_write_csv(fullfile(out.tables, 'T4_margins_poles.csv'), {'joint', 'design', 'Kp', 'Ki', 'Kd', 'Tf', ...
    'wc_rad_s', 'PM_deg', 'GM_dB', 'Ms', 'delay_margin_ms', 'max_pole_radius', 'dom_pole_re', ...
    'dom_pole_im_abs', 'dom_wn', 'dom_zeta', 'robust_PM_min', 'robust_Ms_max', 'robust_max_pole_radius', ...
    'truth_PM', 'truth_GM', 'truth_Ms'}, rows);

if ~er2_is_octave() && license('test', 'control_toolbox')
    er2_write_csv(fullfile(out.tables, 'T4b_toolbox_crosscheck.csv'), {'joint', 'PM_own', 'PM_toolbox', ...
        'GM_own_dB', 'GM_toolbox_dB', 'Ms_own', 'Ms_toolbox', 'rho_own', 'rho_toolbox'}, ...
        er2_toolbox_crosscheck(P, ctrl.final, id.M2, ctrl.analysis.final));
end
if out.plots, plot_design(P, D, ctrl, out); end
end
