function C = er2_make_controller(P, kind, gains, models)
% Controller struct from gains = [Kp Ki Kd] per joint.
%   'initial'  plain PI with static feedforward
%   'final'    PID with filter, dynamic feedforward, rate limit, anti-windup
z5 = zeros(5, 1); one5 = ones(5, 1);
C.Ts = P.Ts; C.qu = P.qu; C.qy = P.qy;
C.umin = P.umin; C.umax = P.umax;
C.Kp = gains(:, 1); C.Ki = gains(:, 2); C.Kd = gains(:, 3);
C.Khat = one5;
C.useFF = 1;

if strcmp(kind, 'initial')
    C.Tf = z5; C.Tt = inf(5, 1); C.R = inf(5, 1);
    C.c1 = z5; C.c2 = z5; C.adv = z5;
    return
end

C.Tf = P.Ts * one5;
C.R = P.R;

% tracking time: sqrt(Ti*Td) for PID, Ti for PI
Ti = C.Kp ./ C.Ki;
Tt = Ti;
pid = C.Kd > 0 & C.Kp > 0;
Tt(pid) = sqrt(Ti(pid) .* C.Kd(pid) ./ C.Kp(pid));
C.Tt = max(Tt, 2 * P.Ts);

% feedforward u = r + (2 zeta/wn) r' + r''/wn^2, advanced by the loop delay
wn = cellfun(@(m) m.wn, models(:));
zeta = cellfun(@(m) m.zeta, models(:));
L = cellfun(@(m) m.L, models(:));
C.c1 = 2 * zeta ./ wn;
C.c2 = 1 ./ wn .^ 2;
C.adv = L + P.Ts / 2;
end
