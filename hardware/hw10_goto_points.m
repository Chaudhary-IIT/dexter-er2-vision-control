% Move the closed fingertip over the five crosses of the target sheet under
% camera feedback. FEEDBACK = false gives the open-loop run for comparison.
FEEDBACK = true;
HOVER = 20;                   % mm above the cross
ABOVE = 50;                   % mm, extra height for the approach
TAG   = '';

o = er2_motion_options(); o.FEEDBACK = FEEDBACK;
K = load('er2_cal.mat'); cal = K.cal;
grip = cal.grip_close;
if ~er2_sheet_check(cal, [HOVER, HOVER + ABOVE]), error('Targets out of reach.'); end

T = er2_targets(cal); n = numel(T);
for i = 1:n
    [T(i).cUp, T(i).jUp] = er2_hw_ik([T(i).xy, HOVER + ABOVE], cal);
    [T(i).cAt, T(i).jAt, ~, ~, msg] = er2_hw_ik([T(i).xy, HOVER], cal);
    fprintf('%s at [%.0f %.0f], aim [%.0f %.0f]: %s\n', T(i).name, T(i).xy0, T(i).xy, msg);
end
input('Sheet in place, area clear, hand on the power switch? Enter to start.', 's');

S = er2_hw_start(o);
S = er2_hw_move(S, [NaN NaN NaN NaN cal.roll grip], S.jref, 1.5, 0.5, 'close gripper');
reached = zeros(n, 3); jerr = zeros(n, 3); err = zeros(n, 1); fb = zeros(n, 1);
for i = 1:n
    up = [T(i).cUp(1:4) cal.roll grip];
    at = [T(i).cAt(1:4) cal.roll grip];
    S = er2_hw_move(S, up, T(i).jUp, 5, 0.5, [T(i).name ' above']);
    S = er2_hw_move(S, at, T(i).jAt, 3, 4.0, [T(i).name ' at']);
    [j, phi, fb(i)] = er2_last_pose(S);
    reached(i, :) = er2_hw_fk(j, phi, cal);
    err(i) = norm(reached(i, :) - [T(i).xy, HOVER]);
    jerr(i, :) = (T(i).jAt - j)';
    S = er2_hw_move(S, up, T(i).jUp, 3, 0.3, [T(i).name ' up']);
end
S = er2_hw_stop(S);

miss = input('Ruler miss at P1..P5 in mm, e.g. [3 5 2 6 4] (Enter = skip): ');
target = [vertcat(T.xy0), HOVER * ones(n, 1)];
Tb = table({T.name}', target, reached, err, jerr, fb, ...
    'VariableNames', {'point', 'target_mm', 'reached_camera_mm', 'error_mm', 'joint_error_deg', 'feedback_fraction'});
if ~isempty(miss), Tb.ruler_miss_mm = miss(:); end
disp(Tb);

name = 'goto5_open';
if FEEDBACK, name = 'goto5_pid'; end
name = [name TAG];
fprintf('%s: camera error mean %.1f mm, max %.1f mm, markers lost %d of %d\n', name, mean(err), max(err), sum(~S.log.ok), numel(S.log.ok));

if ~exist('hw_results', 'dir'), mkdir('hw_results'); end
name = fullfile('hw_results', name);
writetable(Tb, [name '.csv']);
LOG = S.log;
save([name '.mat'], 'LOG', 'T', 'cal', 'o', 'miss');

figure('Name', 'Five targets', 'Position', [50 50 1300 500]);
subplot(1, 2, 1); hold on; grid on; axis equal;
plot(target(:, 2), target(:, 1), 'k+', 'MarkerSize', 14, 'LineWidth', 2);
plot(reached(:, 2), reached(:, 1), 'o', 'LineWidth', 1.5);
text(target(:, 2) + 4, target(:, 1) + 4, {T.name});
set(gca, 'XDir', 'reverse'); xlabel('y (mm, left +)'); ylabel('x (mm)');
legend('target', 'reached', 'Location', 'best');
subplot(1, 2, 2); plot(LOG.t, LOG.jref, '--', LOG.t, LOG.j, '-'); grid on;
xlabel('t (s)'); ylabel('joint angle (deg)');
legend('ref shoulder', 'ref elbow', 'ref wrist', 'shoulder', 'elbow', 'wrist', 'Location', 'best');
exportgraphics(gcf, [name '.png'], 'Resolution', 200);
