function out = er2_mock_arm(action, cmd)
% Real-time stand-in for the arm and the webcam.
%   'reset'          go to home
%   'send', cmd      new 1x6 servo command
%   'grab'           640x480 image with the four green markers
%   'pose'           true [shoulder elbow wrist base] angles, deg
%
% Every joint is dead time + first-order lag + gear play, with the values
% identified on the real arm and a constant sag the calibration knows nothing about.
persistent S
if isempty(S) || strcmp(action, 'reset'), S = init(); end
S = advance(S, toc(S.t0));
out = [];
switch action
    case 'send', S.queue(end + 1, :) = [S.t, cmd([2 3 4 1])];
    case 'grab', out = er2_mock_image(er2_mock_markers(S.y, S.cal));
    case 'pose', out = S.y;
end
end

function S = init()
cal = er2_mock_calibration();
S.a = [[cal.joint.a], cal.base.a];
S.b = [[cal.joint.b], cal.base.b];
S.L = [0.232 0.216 0.192 0.200];
S.tau = [0.080 0.090 0.086 0.090];
S.play = [5.8 5.6 4.8 0];
S.sag = [-3 -2 -1 0];
S.cal = cal;
S.x = S.a + 90 * S.b + S.sag;
S.y = S.x;
S.queue = [-10, 90 * ones(1, 4)];
S.t = 0; S.t0 = tic;
end

function S = advance(S, t_now)
dt = 0.005;
while S.t + dt <= t_now
    S.t = S.t + dt;
    for k = 1:4
        u = S.queue(find(S.queue(:, 1) <= S.t - S.L(k), 1, 'last'), k + 1);
        S.x(k) = S.x(k) + dt / S.tau(k) * (S.a(k) + S.b(k) * u + S.sag(k) - S.x(k));
    end
    S.y = min(max(S.y, S.x - S.play / 2), S.x + S.play / 2);
end
old = find(S.queue(:, 1) < S.t - 1);
S.queue(old(1:end - 1), :) = [];
end
