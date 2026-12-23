function study_tracking(P, ctrl, out)
% Individual moves, simultaneous moves and the pick-and-place cycle.
fprintf('positioning and tracking\n');
S2 = er2_scenarios(P, 'S2');
S3 = er2_scenarios(P, 'S3');

rows = cell(0, 12);
for i = 1:5
    sc = er2_scenarios(P, 'S1', i);
    m = er2_metrics(P, sc, er2_simulate(P, ctrl.final, sc));
    rows = [rows; move_rows('S1 individual (final)', m, P.names, i)];
end
for lab = {'final', 'initial'}
    r.S2.(lab{1}) = er2_simulate(P, ctrl.(lab{1}), S2);
    r.S3.(lab{1}) = er2_simulate(P, ctrl.(lab{1}), S3);
    m = er2_metrics(P, S2, r.S2.(lab{1}));
    rows = [rows; move_rows(sprintf('S2 simultaneous (%s)', lab{1}), m, P.names, 1:5)];
    if strcmp(lab{1}, 'final'), mf = m; end
end
er2_write_csv(fullfile(out.tables, 'T5_positioning_S1_S2.csv'), {'case', 'joint', 'rms_track_deg', ...
    'max_track_deg', 'overshoot_pct', 'settle_s', 'final_err_deg', 'dist_peak_deg', 'dist_recovery_s', ...
    'cmd_TV_deg', 'cmd_changes_per_s_hold', 'peak_speed_deg_s'}, rows);

rows = cell(0, 8);
for lab = {'final', 'initial'}
    m = er2_metrics(P, S3, r.S3.(lab{1}));
    rows = [rows; path_rows(['S3 ' lab{1}], m, P.names)];
    fprintf('  S3 tool tip, %-7s  rms %.2f mm, max %.1f mm\n', lab{1}, m.ee_rms, m.ee_max);
end
er2_write_csv(fullfile(out.tables, 'T6_tracking_S3.csv'), {'case', 'joint', 'rms_track_deg', ...
    'max_track_deg', 'final_err_deg', 'cmd_TV_deg', 'cmd_changes_per_s', 'peak_speed_deg_s'}, rows);

fprintf('  S2 final: %-15s %8s %10s %10s %10s\n', 'joint', 'rms deg', 'overshoot%', 'load deg', 'recovery s');
for i = 1:5
    m = mf.joint(i);
    fprintf('            %-15s %8.3f %10.2f %10.2f %10.2f\n', P.names{i}, m.rms_track, m.overshoot, m.dist_peak, m.dist_rec);
end
if out.plots, plot_tracking(P, S2, S3, r, out); end
end

function rows = move_rows(lab, M, names, idx)
rows = cell(numel(idx), 12);
for n = 1:numel(idx)
    m = M.joint(idx(n));
    rows(n, :) = {lab, names{idx(n)}, m.rms_track, m.max_track, m.overshoot, m.settle, m.final_err, ...
        m.dist_peak, m.dist_rec, m.TV, m.chg_rate, m.om_max};
end
end

function rows = path_rows(lab, M, names)
rows = cell(6, 8);
for i = 1:5
    m = M.joint(i);
    rows(i, :) = {lab, names{i}, m.rms_track, m.max_track, m.final_err, m.TV, m.chg_rate, m.om_max};
end
rows(6, :) = {lab, 'end-effector', M.ee_rms, M.ee_max, '', '', '', ''};
end
