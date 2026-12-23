function [cal, data] = er2_joint_sweep(arm, cam, M, P, cal, home)
% Sweep shoulder, elbow and wrist pitch over +-40 units, both directions, and
% fit angle = a + b*cmd for each. The up/down difference is the gear hysteresis.
levels = [0 10 20 30 40 30 20 10 0 -10 -20 -30 -40 -30 -20 -10 0];
data = cell(1, 3);
for k = 1:3
    ch = k + 1; n = numel(levels);
    X = 90 + levels'; Y = zeros(n, 3);
    for m = 1:n
        cmd = home; cmd(ch) = X(m);
        er2_hw_send(arm, cmd, 30); er2_hw_hold(arm, 1.5);
        j = zeros(3, 15);
        for i = 1:15
            [P, ok] = er2_marker_find(cam.grab(), M, P);
            j(:, i) = er2_hw_joints(P, cal, 0);
        end
        Y(m, :) = mean(j, 2)';
        fprintf('ch%d cmd %3d -> %7.2f %7.2f %7.2f deg\n', ch, X(m), Y(m, :));
        if ~ok, warning('markers lost'); end
    end
    er2_hw_send(arm, home, 30); er2_hw_hold(arm, 1.5);

    y = Y(:, k);
    c = polyfit(X, y, 1);
    up = [true; diff(X) > 0]; gap = [];
    for v = unique(X)'
        if any(X == v & up) && any(X == v & ~up)
            gap(end + 1) = abs(mean(y(X == v & ~up)) - mean(y(X == v & up)));
        end
    end
    cal.joint(k) = struct('ch', ch, 'a', c(2), 'b', c(1), 'hyst', mean(gap), 'rms', sqrt(mean((y - polyval(c, X)).^2)));
    data{k} = [X, Y];
    fprintf('ch%d: angle = %.2f + %.4f*cmd, rms %.2f, hysteresis %.2f deg\n', ch, c(2), c(1), cal.joint(k).rms, cal.joint(k).hyst);
end
end
