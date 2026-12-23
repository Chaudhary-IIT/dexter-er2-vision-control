function id = study_identification(P, out)
% Fit M0/M1/M2 to every joint and check them on separate validation data.
fprintf('identification\n');
names = {'M0', 'M1', 'M2'};
rows = cell(0, 11);
for i = 1:5
    [t, u, y] = er2_id_experiment(P, i, 6, 1000 + (i - 1));
    [tv, uv, yv] = er2_id_experiment(P, i, 10, 1100 + (i - 1));
    [tl, ul, yl] = er2_id_experiment(P, i, 30, 1200 + (i - 1));
    [res, st, sd] = er2_fit_models(t, u, y);
    [sv, dv] = steps_of(tv, uv);
    [sl, dl] = steps_of(tl, ul);
    for k = 1:3
        m = res.(names{k});
        m.fit_est = er2_fitpct(y, er2_model_predict(names{k}, m, t, st, sd));
        m.fit_val = er2_fitpct(yv, er2_model_predict(names{k}, m, tv, sv, dv));
        m.fit_large = er2_fitpct(yl, er2_model_predict(names{k}, m, tl, sl, dl));
        m.aic = numel(y) * log(m.sse / numel(y)) + 2 * m.p;
        res.(names{k}) = m;
        tau = NaN; wn = NaN; zeta = NaN;
        if isfield(m, 'tau'), tau = m.tau; end
        if isfield(m, 'wn'), wn = m.wn; zeta = m.zeta; end
        rows(end + 1, :) = {P.names{i}, names{k}, m.K, m.L, tau, wn, zeta, ...
            m.fit_est, m.fit_val, m.fit_large, m.aic};
    end
    id.fits{i} = res;
    id.data{i} = struct('t', t, 'u', u, 'y', y, 'st', st, 'sd', sd, ...
        'tl', tl, 'ul', ul, 'yl', yl, 'sl', sl, 'dl', dl);
    id.M1{i} = struct('type', 'FOPDT', 'K', res.M1.K, 'tau', res.M1.tau, 'L', res.M1.L);
    id.M2{i} = struct('type', 'SOPDT', 'K', res.M2.K, 'wn', res.M2.wn, 'zeta', res.M2.zeta, 'L', res.M2.L);
end
er2_write_csv(fullfile(out.tables, 'T1_identification.csv'), {'joint', 'model', 'K', 'L_s', 'tau_s', ...
    'wn_rad_s', 'zeta', 'fit_est_pct', 'fit_val_pct', 'fit_large_pct', 'AIC'}, rows);
if out.plots, plot_identification(P, id, out); end
end

function [st, sd] = steps_of(t, u)
du = diff(u);
k = find(abs(du) > 0);
st = t(k + 1); sd = du(k);
end
