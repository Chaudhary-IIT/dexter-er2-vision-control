function M = er2_metrics(P, sc, out, band)
% Per-joint metrics on the true joint angle: tracking error, overshoot,
% settling, load rejection and command activity. S3 adds the tool-tip error (mm).
if nargin < 4, band = 0.25; end
t = out.t; th = out.theta; uq = out.uq; Ts = t(2) - t(1);
M = struct();
if strcmp(sc.kind, 'p2p')
    t0 = sc.tmove(1); t1 = sc.tmove(2); td = sc.tdist;
    for i = 1:5
        tgt = sc.kq(end, i);
        dq = tgt - sc.kq(1, i);
        e = out.r(:, i) - th(:, i);
        w = (t >= t0) & (t <= t1 + 0.5);
        m.rms_track = sqrt(mean(e(w) .^ 2));
        m.max_track = max(abs(e(w)));
        post = (t >= t1) & (t < td);
        if dq ~= 0
            m.overshoot = max(0, max(sign(dq) * (th(post, i) - tgt))) / abs(dq) * 100;
        else
            m.overshoot = 0;
        end
        ob = find(post & (abs(th(:, i) - tgt) > band));
        if isempty(ob), m.settle = 0; else, m.settle = t(ob(end)) + Ts - t1; end
        fw = (t >= td - 1.0) & (t < td);
        m.final_err = mean(abs(th(fw, i) - tgt));
        aw = t >= td;
        m.dist_peak = max(abs(th(aw, i) - tgt));
        ob = find(aw & (abs(th(:, i) - tgt) > band));
        if isempty(ob), m.dist_rec = 0; else, m.dist_rec = t(ob(end)) - td + Ts; end
        du = abs(diff(uq(:, i)));
        m.TV = sum(du);
        hw = (t(2:end) >= t1 + 1.0) & (t(2:end) < td);
        m.chg_rate = sum(du(hw) > 0) / (sum(hw) * Ts);
        m.om_max = out.om_max(i);
        M.joint(i) = m;
    end
else
    for i = 1:5
        e = out.r(:, i) - th(:, i);
        du = abs(diff(uq(:, i)));
        m = struct('rms_track', sqrt(mean(e .^ 2)), 'max_track', max(abs(e)), ...
            'final_err', mean(abs(e(t >= sc.Tend - 1.0))), 'TV', sum(du), ...
            'chg_rate', sum(du > 0) / sc.Tend, 'om_max', out.om_max(i));
        M.joint(i) = m;
    end
    en = er2_ee_error(P, out);
    M.ee_rms = sqrt(mean(en .^ 2)); M.ee_max = max(en);
end
end
