function test_kinematics()
% FK(IK(p)) = p over the workspace, and unreachable points are refused.
cal = er2_mock_calibration();
lim = er2_hw_limits();
n = 0;
for x = 180:20:300
    for y = -60:20:60
        for z = [15 40 80]
            [cmd, j, phi, ok] = er2_hw_ik([x y z], cal);
            if ~ok, continue; end
            n = n + 1;
            assert(norm(er2_hw_fk(j, phi, cal) - [x y z]) < 1e-9);
            assert(all(cmd(1:4) >= lim.min(1:4) & cmd(1:4) <= lim.max(1:4)));
        end
    end
end
assert(n > 80);
[~, ~, ~, ok] = er2_hw_ik([600 0 20], cal);
assert(~ok);
end
