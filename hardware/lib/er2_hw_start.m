function S = er2_hw_start(o)
% Connect arm and camera, load calibration and gains, go home, start the clock.
C = er2_load_config();
K = load('er2_cal.mat');
G = load('er2_hw_gains.mat');
S.M = C.M; S.cal = K.cal; S.Ts = G.Ts; S.o = o;
for k = 1:3
    d = G.G([G.G.ch] == k + 1).D.final;
    S.Kp(k, 1) = d.Kp; S.Ki(k, 1) = d.Ki;
end

S.arm = er2_hw_open(C.PORT);
S.cam = er2_cam_open();
S.cmd = [90 90 90 90 S.cal.roll S.cal.grip_open];
er2_hw_send(S.arm, S.cmd, 20);
er2_hw_hold(S.arm, 3);

S.P = C.P0;
for i = 1:30
    [S.P, ok] = er2_marker_find(S.cam.grab(), S.M, S.P);
    if ok && i >= 5, break; end
end
S.jref = er2_hw_joints(S.P, S.cal, 0);
if ~ok
    if o.FEEDBACK
        S.cam.close(); er2_hw_close(S.arm);
        error('ER2:nomarkers', 'Not all markers visible at home. Run er2_cam_test, then hw02_marker_setup if needed.');
    end
    S.jref = er2_home_angles(S.cal);
end

S.x = zeros(3, 1); S.vprev = 90 * ones(3, 1); S.jprev = nan(3, 1);
S.tstop = -Inf; S.outliers = 0; S.hold = false; S.rel = false;
S.log = struct('t', [], 'cmd', [], 'cref', [], 'jref', [], 'j', [], 'ok', [], 'fb', [], 'phi', [], 'label', {{}});
S.k = 0; S.t0 = tic;
end
