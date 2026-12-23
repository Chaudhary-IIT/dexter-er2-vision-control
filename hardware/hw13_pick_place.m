% Pick an object from one or more of the five crosses, lift it, show it at the
% home pose and put it back.
%
% With NUDGE = true the open gripper can be corrected before it closes. The
% correction is stored per cross and used from then on.
WHICH  = 2;                   % crosses to pick from, e.g. [2 1 3]
OBJ_H  = 28;                  % object height, mm (grasped at half height)
LIFT   = 60;                  % mm above the object
PUT_DZ = -2;                  % mm, set down slightly lower than grasped
NUDGE  = true;
TAG    = '';

o = er2_motion_options();
K = load('er2_cal.mat'); cal = K.cal;
gO = cal.grip_open; gC = cal.grip_close;
T = er2_targets(cal);
zg = OBJ_H / 2; zu = OBJ_H + LIFT;
if ~er2_sheet_check(cal, [zg, zu]), error('Targets out of reach.'); end

G = zeros(5, 3);              % taught grasp corrections [out left up]
if exist('er2_grasp_corr.mat', 'file'), Q = load('er2_grasp_corr.mat'); G = Q.G; end
for i = WHICH
    T(i).pg = [T(i).xy, zg] + G(i, :);
    [T(i).cUp, T(i).jUp, ~, ok1] = er2_hw_ik([T(i).pg(1:2), zu], cal);
    [T(i).cAt, T(i).jAt, ~, ok2, msg] = er2_hw_ik(T(i).pg, cal);
    if ~(ok1 && ok2), error('%s cannot be reached (%s).', T(i).name, msg); end
end
input('Object in place, area clear, hand on the power switch? Enter to start.', 's');

S = er2_hw_start(o);
upright = er2_home_angles(cal);
arm = @(c, g) [c(1:4) cal.roll g];
for i = WHICH
    t = T(i); n = t.name;
    if i ~= WHICH(1), input(sprintf('Put the object on %s, hands clear, then Enter.', n), 's'); end
    S = er2_hw_move(S, arm(t.cUp, gO), t.jUp, 5, 0.5, [n ' above']);
    S = er2_hw_move(S, arm(t.cAt, gO), t.jAt, 3, 1.0, [n ' grasp']);
    while NUDGE
        v = er2_read_nudge('  nudge the open gripper [out left up] mm (Enter = close): ');
        if isempty(v), break; end
        [c, j, ~, ok, msg] = er2_hw_ik(t.pg + v, cal);
        if ~ok, fprintf(2, '  cannot reach that (%s)\n', msg); continue; end
        t.pg = t.pg + v; t.cAt = c; t.jAt = j;
        [t.cUp, t.jUp] = er2_hw_ik([t.pg(1:2), zu], cal);
        S = er2_hw_move(S, arm(c, gO), j, 1.5, 1.0, [n ' grasp']);
        G(i, :) = G(i, :) + v;
        save('er2_grasp_corr.mat', 'G');
    end
    T(i) = t;

    S = er2_gripper(S, gC, t.jAt, 2.0, 0.5, [n ' close']);
    S = er2_hw_move(S, arm(t.cUp, gC), t.jUp, 3, 1.0, [n ' lift']);
    S = er2_hw_move(S, arm([90 90 90 90], gC), upright, 5, 3.0, [n ' held up']);
    S = er2_hw_move(S, arm(t.cUp, gC), t.jUp, 5, 0.5, [n ' back above']);

    % settle 12 mm above, then touch down without feedback and open slowly
    [cQ, jQ, ~, okQ] = er2_hw_ik(t.pg + [0 0 12], cal);
    if okQ, S = er2_hw_move(S, arm(cQ, gC), jQ, 4, 2.0, [n ' before put']); end
    [cP, jP, ~, okP] = er2_hw_ik(t.pg + [0 0 PUT_DZ], cal);
    if ~okP, cP = t.cAt; jP = t.jAt; end
    S.rel = true;
    S = er2_hw_move(S, arm(cP, gC), jP, 3, 1.0, [n ' put down']);
    S.rel = false;
    S = er2_gripper(S, gC, jP, 0.1, 1.0, [n ' wait']);
    S = er2_gripper(S, gO, jP, 2.0, 0.5, [n ' release']);
    S = er2_hw_move(S, arm(t.cUp, gO), t.jUp, 3, 0.3, [n ' clear']);
end
S = er2_hw_stop(S);

ok = lower(input('Which picks succeeded? One letter per location, e.g. yn: ', 's')) == 'y';
rows = {};
for i = WHICH
    [j, phi, fb] = er2_last_pose(S, [T(i).name ' grasp']);
    rows(end + 1, :) = {T(i).name, (T(i).jAt - j)', norm(er2_hw_fk(j, phi, cal) - T(i).pg), fb};
end
Tb = cell2table(rows, 'VariableNames', {'point', 'joint_error_deg', 'grasp_error_mm', 'feedback_fraction'});
disp(Tb);
fprintf('%d of %d picks succeeded, markers lost %d of %d\n', sum(ok), numel(WHICH), sum(~S.log.ok), numel(S.log.ok));

if ~exist('hw_results', 'dir'), mkdir('hw_results'); end
name = fullfile('hw_results', ['pick_pid' TAG]);
writetable(Tb, [name '.csv']);
LOG = S.log;
save([name '.mat'], 'LOG', 'T', 'cal', 'o', 'ok', 'Tb');
figure('Name', 'Pick and place', 'Position', [50 50 1300 700]);
subplot(2, 1, 1); plot(LOG.t, LOG.jref, '--', LOG.t, LOG.j, '-'); grid on; ylabel('joint angle (deg)');
legend('ref shoulder', 'ref elbow', 'ref wrist', 'shoulder', 'elbow', 'wrist', 'Location', 'eastoutside');
subplot(2, 1, 2); plot(LOG.t, LOG.cmd(:, [1 6])); grid on; ylabel('command'); xlabel('t (s)');
legend('base', 'gripper', 'Location', 'eastoutside');
exportgraphics(gcf, [name '.png'], 'Resolution', 200);
