function S = er2_hw_move(S, cmdB, jB, T, dwell, label)
% Smooth move to a target under camera feedback, then hold for dwell seconds.
%   cmdB  1x6 target commands, NaN leaves a channel alone
%   jB    target [shoulder elbow wrist] angles, NaN = no feedback
%
% The commands follow a quintic blend and the PI loop adds a correction as long
% as the base is close to the camera plane and all markers are visible. When the
% joints have settled the corrected commands are latched: with 4-6 deg of gear
% hysteresis the integrator would otherwise keep hunting.
%   S.hold = true   arm frozen, only the gripper moves
%   S.rel  = true   no feedback, follow the IK increment only (touch-down)
o = S.o; cal = S.cal; Ts = S.Ts; lim = er2_hw_limits();
slope = [cal.joint.b]';
v0 = S.vprev; cmdA = S.cmd; jA = S.jref;
cmdB(isnan(cmdB)) = cmdA(isnan(cmdB));
if any(isnan(jB)), jB = nan(3, 1); end

latched = S.hold && o.FEEDBACK;
latched_fb = latched;
inband = 0;

n1 = max(1, round(T / Ts)); n2 = round(dwell / Ts);
s = (1:n1)' / n1;
s = [10 * s.^3 - 15 * s.^4 + 6 * s.^5; ones(n2, 1)];

% skip the samples missed while waiting for user input
if toc(S.t0) > (S.k + 1) * Ts, S.k = ceil(toc(S.t0) / Ts); end

for k = 1:numel(s)
    while toc(S.t0) < S.k * Ts, end
    t = toc(S.t0); S.k = S.k + 1;
    moving = k <= n1;
    if moving, S.tstop = t; end
    cref = cmdA + s(k) * (cmdB - cmdA);
    jref = jA + s(k) * (jB - jA);
    phi = cal.base.a + cal.base.b * cref(1);

    Pold = S.P;
    [S.P, ok] = er2_marker_find(S.cam.grab(), S.M, S.P);
    j = er2_hw_joints(S.P, cal, phi);
    if ok && any(abs(j - S.jprev) > o.YJUMP)
        ok = false; S.P = Pold; j = S.jprev; S.outliers = S.outliers + 1;
    end
    S.jprev = j;

    fb = o.FEEDBACK && ok && abs(phi) <= o.PHIMAX && ~any(isnan(jref)) && ~latched && ~S.rel;
    out = round(cref);
    if S.rel
        S.vprev = v0 + (cref(2:4) - cmdA(2:4))';
        out(2:4) = round(S.vprev');
    elseif latched && o.FEEDBACK
        out(2:4) = round(S.vprev');
    elseif fb
        e = jref - j;
        if ~moving
            inband = (inband + 1) * all(abs(e) < o.BAND);
            if inband >= 3 || t - S.tstop > o.LATCH, latched = true; latched_fb = true; end
        end
        eI = e;
        eI(abs(e) < o.DZ) = 0;
        if t - S.tstop < o.FREEZE, eI(:) = 0; end
        e(abs(e) < o.DZP) = 0;

        u = o.KPS * S.Kp .* e + S.x;                          % correction in deg
        v = cref(2:4)' + u ./ slope;                          % command units
        v = S.vprev + min(max(v - S.vprev, -o.SLEW * Ts), o.SLEW * Ts);
        v = min(max(v, lim.min(2:4)'), lim.max(2:4)');
        u_sat = (v - cref(2:4)') .* slope;
        S.x = S.x + Ts * S.Ki .* eI + 0.5 * (u_sat - u);      % integral + anti-windup
        S.vprev = v;
        out(2:4) = round(v');
    else
        S.vprev = cref(2:4)';
    end
    if ~moving && ~fb && ~latched && o.FEEDBACK && t - S.tstop > o.LATCH, latched = true; end

    out = min(max(out, lim.min), lim.max);
    er2_hw_send(S.arm, out, 180);

    S.log.t(end + 1, 1) = t;           S.log.cmd(end + 1, :) = out;
    S.log.cref(end + 1, :) = cref;     S.log.jref(end + 1, :) = jref';
    S.log.j(end + 1, :) = j';          S.log.ok(end + 1, 1) = ok;
    S.log.fb(end + 1, 1) = fb || (latched && latched_fb);
    S.log.phi(end + 1, 1) = phi;       S.log.label{end + 1, 1} = label;
end
S.cmd = cmdB; S.jref = jB;
end
