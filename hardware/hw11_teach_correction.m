% Teach the task-space correction map: go to a few spots spread over the sheet
% and record where the tip really ended up. Six to eight spots, near and far,
% left and right. Points are kept between runs (er2_corr_reset clears them).
%
% MODE  'measure'  the tip stops HOVER mm above the spot and the miss is typed in
%       'touch'    the tip is nudged until it touches the spot
MODE  = 'measure';
HOVER = 20;                   % mm

o = er2_motion_options();
K = load('er2_cal.mat'); cal = K.cal; grip = cal.grip_close;
D = zeros(0, 6);
if exist('er2_corr_points.mat', 'file'), Q = load('er2_corr_points.mat'); D = Q.D; end
fprintf('%d spots taught so far. Suggested [d y]: [40 0] [40 50] [40 -50] [70 25] [70 -25] [100 0] [100 50] [100 -50]\n', size(D, 1));
input('Sheet taped, area clear, hand on the power switch? Enter to start.', 's');

S = er2_hw_start(o);
S = er2_hw_move(S, [NaN NaN NaN NaN cal.roll grip], S.jref, 1.5, 0.5, 'close gripper');
touch = strcmp(MODE, 'touch');
while true
    s = input('Spot [d y] on the sheet in mm (Enter = finish): ');
    if isempty(s), break; end
    p = [cal.R0 + s(1), s(2), 0];
    h = HOVER;
    if touch, h = 5; end
    [cU, jU, okU] = er2_aim(p + [0 0 40], cal);
    [cT, jT, okT, msg, aim] = er2_aim(p + [0 0 h], cal);
    if ~(okU && okT), fprintf(2, '  cannot reach that spot (%s)\n', msg); continue; end
    S = er2_goto(S, cU, jU, 5, 0.5, 'teach above', grip);
    S = er2_goto(S, cT, jT, 3, 2.0, 'teach', grip);

    if touch
        while true
            v = er2_read_nudge('  nudge [out left up] mm until the tip touches the spot (Enter = done): ');
            if isempty(v), break; end
            [cT, jT, ~, ok, msg] = er2_hw_ik(aim + v, cal);
            if ~ok, fprintf(2, '  cannot reach that (%s)\n', msg); continue; end
            aim = aim + v;
            S = er2_goto(S, cT, jT, 1.5, 1.0, 'teach', grip);
        end
        offset = aim - p;
        [cU, jU] = er2_hw_ik(aim + [0 0 35], cal);
    else
        e = er2_read_nudge('  where is the tip relative to the spot? [out left] mm (Enter = skip): ');
        if isempty(e), S = er2_goto(S, cU, jU, 2, 0.3, 'teach up', grip); continue; end
        offset = aim - p - [e(1:2), h];
        p(3) = h;
    end
    S = er2_goto(S, cU, jU, 2, 0.3, 'teach up', grip);
    D(end + 1, :) = [p, offset];
    save('er2_corr_points.mat', 'D');
    fprintf('  spot %d: offset [%+.0f %+.0f %+.0f] mm\n', size(D, 1), offset);
end
er2_hw_stop(S);

if ~isempty(D)
    M = er2_fit_corr(D);
    save('er2_corr_model.mat', 'M');
end
