% Identify every measured joint from its step test and design its controller.
Ts = 0.1;
C = er2_load_config();
rows = {};
G = struct('ch', {}, 'mdl', {}, 'D', {});
for j = 1:numel(C.cfg.ch)
    ch = C.cfg.ch(j);
    m = er2_hw_identify(fullfile('hw_results', sprintf('step_ch%d_v180.csv', ch)));
    D = er2_hw_design(m, Ts, true);
    G(j) = struct('ch', ch, 'mdl', m, 'D', D);
    a = D.initial; b = D.final;
    rows(end + 1, :) = {ch, m.K, 1e3 * m.L, 1e3 * m.tau, m.fit, a.Ki, a.Ms, a.PM, b.Kp, b.Ki, b.Ms, b.PM, b.GM, 1e3 * b.DM};
end
save('er2_hw_gains.mat', 'G', 'Ts');
T = cell2table(rows, 'VariableNames', {'ch', 'K', 'L_ms', 'tau_ms', 'fit_pct', 'Ki_init', 'Ms_init', 'PM_init', ...
    'Kp_final', 'Ki_final', 'Ms_final', 'PM_final', 'GM_final_dB', 'DM_final_ms'});
disp(T);
writetable(T, fullfile('hw_results', 'HW_T1_models_and_gains.csv'));
