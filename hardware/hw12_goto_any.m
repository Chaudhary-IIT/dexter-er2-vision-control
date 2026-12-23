% Go to any spot typed in as [d y] or [d y h]: d from the sheet's top edge, y
% from its centre line (left +), h above the paper. Uses the camera loop and the
% correction map, and logs the miss measured at every spot.
HOVER = 20;                   % default height, mm
TAG   = '';

o = er2_motion_options();
o.LATCH = 1.0; o.BAND = 2.0; o.DZP = 1.5; o.KPS = 0.7;      % calmer hold with the arm stretched out
K = load('er2_cal.mat'); cal = K.cal; grip = cal.grip_close;
input('Sheet taped, area clear, hand on the power switch? Enter to start.', 's');

S = er2_hw_start(o);
S = er2_hw_move(S, [NaN NaN NaN NaN cal.roll grip], S.jref, 1.5, 0.5, 'close gripper');
R = zeros(0, 6);
while true
    s = input('Spot [d y] or [d y h] in mm (Enter = finish): ');
    if isempty(s), break; end
    if numel(s) < 3, s(3) = HOVER; end
    p = [cal.R0 + s(1), s(2), s(3)];
    [cU, jU, okU] = er2_aim(p + [0 0 40], cal);
    [cA, jA, okA, msg] = er2_aim(p, cal);
    if ~(okU && okA), fprintf(2, '  cannot reach that spot (%s)\n', msg); continue; end
    S = er2_goto(S, cU, jU, 5, 0.5, 'above', grip);
    S = er2_goto(S, cA, jA, 3, 2.0, 'at', grip);
    [j, ~, fb] = er2_last_pose(S);
    miss = input('  miss on the sheet in mm, one number or [out left] (Enter = skip): ');
    if isempty(miss), miss = NaN; end
    R(end + 1, :) = [s, norm(miss), max(abs(jA - j)), fb];
    S = er2_goto(S, cU, jU, 3, 0.3, 'up', grip);
end
S = er2_hw_stop(S);
if isempty(R), return; end

Tb = array2table(R, 'VariableNames', {'d_mm', 'y_mm', 'height_mm', 'miss_mm', 'max_joint_error_deg', 'feedback_fraction'});
disp(Tb);
fprintf('%d spots, miss mean %.1f mm, max %.1f mm\n', size(R, 1), mean(R(:, 4), 'omitnan'), max(R(:, 4)));
if ~exist('hw_results', 'dir'), mkdir('hw_results'); end
name = fullfile('hw_results', ['goto_any_pid' TAG]);
writetable(Tb, [name '.csv']);
LOG = S.log;
save([name '.mat'], 'LOG', 'R', 'cal', 'o');
