% Camera-feedback joint control on the real arm: +-AMP steps or smooth moves of
% one or more joints.
%
% MODE  'open'     command = reference, servo on its own
%       'initial'  integral-only design
%       'final'    PI + feedforward + anti-windup + rate limit
%       'final2'   final, with the integrator frozen for FREEZE s after every
%                  reference change and the static gain in the feedforward
MODE   = 'final2';
JOINTS = 1;                   % index into cfg.ch, e.g. [1 2 3] = all three at once
REF    = 'steps';             % 'steps' or 'smooth'
AMP    = 20;                  % deg
OFF    = {};                  % provisions to disable: 'ff' 'antiwindup' 'slew' 'deadzone'
TAG    = '';
SLEW   = 90;                  % deg/s
DZ     = 0.5;                 % deg
FREEZE = 0.5;                 % s
YJUMP  = 25;                  % deg

C = er2_load_config();
M = C.M; cfg = C.cfg;
load('er2_hw_gains.mat', 'G', 'Ts');
nj = numel(JOINTS); AMP = AMP .* ones(1, nj);
ch = cfg.ch(JOINTS);
is_on = @(name) ~any(strcmp(OFF, name));

Kp = zeros(1, nj); Ki = zeros(1, nj); Kh = ones(1, nj);
for j = 1:nj
    g = G([G.ch] == ch(j));
    switch MODE
        case 'initial'
            Ki(j) = g.D.initial.Ki;
        case 'final'
            Kp(j) = g.D.final.Kp; Ki(j) = g.D.final.Ki; Kh(j) = g.mdl.K;
        case 'final2'
            Kp(j) = g.D.final.Kp; Ki(j) = g.D.final.Ki;
            A = readmatrix(fullfile('hw_results', sprintf('static_ch%d.csv', ch(j))));
            c = polyfit(A(:, 1), A(:, 2), 1); Kh(j) = c(1);
    end
end
use_ff = is_on('ff') && ~strcmp(MODE, 'initial');
use_aw = is_on('antiwindup') && ~strcmp(MODE, 'open');
use_slew = is_on('slew') && ~strcmp(MODE, 'open');
use_freeze = strcmp(MODE, 'final2');
dead = DZ * is_on('deadzone');

seg = [1.5 0; 4 1; 4 -1; 4 0];                  % [duration (s), level / AMP]
tb = [0; cumsum(seg(:, 1))];
N = floor(tb(end) / Ts);

arm = er2_hw_open(C.PORT); cam = er2_cam_open();
er2_hw_send(arm, 90 * ones(1, 6), 20); er2_hw_hold(arm, 3);
[~, P] = er2_hw_measure(cam, M, cfg, C.P0, 5);
lim = er2_hw_limits(); lo = lim.min(ch) - 90; hi = lim.max(ch) - 90;
x = zeros(1, nj); v_old = x; y_old = x; r_old = x; tchg = -Inf;
LOG = struct('t', zeros(N, 1), 'r', zeros(N, nj), 'y', zeros(N, nj), 'u', zeros(N, nj), 'ok', false(N, 1), 'outliers', 0);
t0 = tic;
for k = 1:N
    tk = (k - 1) * Ts;
    while toc(t0) < tk, end
    LOG.t(k) = toc(t0);

    Pold = P;
    [P, ok] = er2_marker_find(cam.grab(), M, P);
    q = er2_marker_angles(P, cfg); y = q(JOINTS)';
    if ok && k > 1 && any(abs(y - y_old) > YJUMP)
        ok = false; P = Pold; y = y_old; LOG.outliers = LOG.outliers + 1;
    end
    y_old = y;

    r = reference(tk, tb, seg, REF) * AMP;
    if any(abs(r - r_old) > 1e-9), tchg = tk; end
    r_old = r;
    e = (r - y) * ok;
    eI = e .* (abs(e) >= dead);
    if use_freeze && tk - tchg < FREEZE, eI(:) = 0; end

    u = use_ff * r ./ Kh + Kp .* e + x;
    v = u;
    if use_slew, v = v_old + min(max(u - v_old, -SLEW * Ts), SLEW * Ts); end
    v = min(max(v, lo), hi);
    x = x + Ts * Ki .* eI + use_aw * 0.5 * (v - u);
    v_old = v;

    cmd = nan(1, 6); cmd(ch) = 90 + round(v);
    er2_hw_send(arm, cmd, 180);
    LOG.r(k, :) = r; LOG.y(k, :) = y; LOG.u(k, :) = round(v); LOG.ok(k) = ok;
end
er2_hw_send(arm, 90 * ones(1, 6), 20);
cam.close(); er2_hw_close(arm);

name = ['cl_' MODE '_' REF '_ch' sprintf('%d', ch) strjoin(strcat('_no', OFF), '') TAG];
lost = sum(~LOG.ok);
fprintf('%s: %d samples, markers lost in %d (%d outliers)\n', name, N, lost, LOG.outliers);
if lost > 0.05 * N, warning('Too many lost frames, this run is not valid.'); end
T = er2_hw_metrics(LOG, tb, seg, AMP);
disp(T);

if ~exist('hw_results', 'dir'), mkdir('hw_results'); end
name = fullfile('hw_results', name);
writetable(T, [name '_metrics.csv']);
save([name '.mat'], 'LOG', 'MODE', 'JOINTS', 'ch', 'Kp', 'Ki', 'Kh', 'OFF', 'Ts', 'AMP', 'REF', 'TAG', 'DZ', 'FREEZE');
figure('Name', MODE);
for j = 1:nj
    subplot(nj, 1, j);
    plot(LOG.t, LOG.r(:, j), 'k--', LOG.t, LOG.y(:, j), 'b.-'); hold on; stairs(LOG.t, LOG.u(:, j), 'r');
    grid on; ylabel(sprintf('ch %d (deg)', ch(j)));
    legend('reference', 'measured', 'command', 'Location', 'best');
end
xlabel('t (s)');
exportgraphics(gcf, [name '.png'], 'Resolution', 200);

function r = reference(t, tb, seg, REF)
i = find(t >= tb(1:end - 1), 1, 'last');
r = seg(i, 2);
if strcmp(REF, 'smooth')
    from = seg(max(i - 1, 1), 2);
    s = min((t - tb(i)) / 1.5, 1);
    r = from + (r - from) * (10 * s^3 - 15 * s^4 + 6 * s^5);
end
end
