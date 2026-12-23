function er2_mock_config()
% Write the three setup files the hardware scripts expect (er2_hw_config.mat,
% er2_cal.mat, er2_hw_gains.mat) into the current folder.
if exist(fullfile(pwd, 'er2_cal.mat'), 'file')
    error('This folder already has a calibration. Run the mock in an empty folder.');
end
cal = er2_mock_calibration();
save('er2_cal.mat', 'cal');

home = [er2_home_angles(cal)', cal.base.a + 90 * cal.base.b];
P0 = er2_mock_markers(home, cal);
M.hsv = repmat([0.354 0.65 1], 4, 1);
M.htol = 0.05; M.smin = 0.3 * ones(4, 1); M.vmin = 0.5 * ones(4, 1);
M.amin = 15; M.jump = 60;
M.roi = true(480, 640);
cfg.ch = [2 3 4]; cfg.sign = [-1; -1; -1]; cfg.home = er2_segment_angles(P0);
PORT = 'MOCK';
save('er2_hw_config.mat', 'M', 'cfg', 'P0', 'PORT');

Ts = 0.1;
K = [1.206 1.030 1.053]; L = [0.232 0.216 0.192]; tau = [0.080 0.090 0.086];
for k = 1:3
    mdl = struct('K', K(k), 'L', L(k), 'tau', tau(k), 'c', 0);
    G(k) = struct('ch', k + 1, 'mdl', mdl, 'D', er2_hw_design(mdl, Ts));
end
save('er2_hw_gains.mat', 'G', 'Ts');
end
