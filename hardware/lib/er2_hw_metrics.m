function T = er2_hw_metrics(LOG, tb, seg, AMP)
% Rise time, overshoot, settling, steady error (last 1 s) and IAE for every joint
% and reference change. tb, seg, AMP describe the step sequence.
rows = {};
t = LOG.t;
for j = 1:size(LOG.y, 2)
    for i = 2:size(seg, 1)
        a = seg(i - 1, 2) * AMP(j); b = seg(i, 2) * AMP(j); d = b - a;
        if d == 0, continue; end
        in = t >= tb(i) & t < tb(i + 1); tt = t(in) - tb(i); yy = LOG.y(in, j); rr = LOG.r(in, j);
        f = (yy - a) / d;
        i10 = find(f >= 0.1, 1); i90 = find(f >= 0.9, 1);
        rise = NaN; if ~isempty(i10) && ~isempty(i90), rise = tt(i90) - tt(i10); end
        os = max(0, 100 * (max(f) - 1));
        band = max(1, 0.05 * abs(d));
        out = find(abs(yy - b) > band, 1, 'last');
        if isempty(out), ts = 0; elseif out == numel(tt), ts = NaN; else, ts = tt(out + 1); end
        last = tt > tt(end) - 1;
        ess = mean(b - yy(last));
        iae = trapz(tt, abs(rr - yy));
        rows(end + 1, :) = {j, a, b, rise, os, ts, ess, iae};
    end
end
T = cell2table(rows, 'VariableNames', {'joint', 'from', 'to', 'rise_s', 'overshoot_pct', 'settle_s', 'ess_deg', 'IAE_deg_s'});
end
