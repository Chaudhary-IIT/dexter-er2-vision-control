function test_camera_loop()
% The real motion code on the simulated arm (dead time, 5-6 deg gear play,
% unknown sag): camera feedback has to beat the servo on its own.
here = fileparts(mfilename('fullpath'));
work = tempname(); mkdir(work);
old = cd(work); addpath(fullfile(here, 'clock'));
cleanup = onCleanup(@() restore(old, fullfile(here, 'clock')));
evalc('er2_mock_config();');
open_loop = run_points(false);
camera = run_points(true);
fprintf('        mean joint error: %.2f deg open loop, %.2f deg with camera\n', open_loop, camera);
assert(camera < 1.5 && camera < 0.6 * open_loop);
end

function err = run_points(feedback)
o = er2_motion_options(); o.FEEDBACK = feedback;
S = er2_hw_start(o);
T = er2_targets(S.cal);
e = zeros(3, numel(T));
for i = 1:numel(T)
    [c1, j1] = er2_hw_ik([T(i).xy, 70], S.cal);
    [c2, j2] = er2_hw_ik([T(i).xy, 20], S.cal);
    S = er2_goto(S, c1, j1, 5, 0.5, 'above', S.cal.grip_close);
    S = er2_goto(S, c2, j2, 3, 3.0, 'at', S.cal.grip_close);
    truth = er2_mock_arm('pose');
    e(:, i) = abs(j2' - truth(1:3))';
end
er2_hw_stop(S);
assert(all(S.log.ok));
err = mean(e(:));
end

function restore(folder, clock)
cd(folder); rmpath(clock);
end
