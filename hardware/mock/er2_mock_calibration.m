function cal = er2_mock_calibration()
% Calibration of the real arm as measured on 16/17 November.
cal.L1 = 90; cal.L2 = 85; cal.L3 = 215; cal.H = 100;      % mm
cal.R0 = 170; cal.fwd = 1; cal.tilt = 1.25; cal.delta3 = 9.6;
cal.joint = struct('ch', {2, 3, 4}, 'a', {185.90, 88.91, 92.63}, 'b', {-1.0916, -0.9881, -1.0645}, ...
                   'hyst', {5.8, 5.6, 4.8}, 'rms', {3.0, 2.7, 2.5});
cal.base = struct('a', 83.52, 'b', -0.8973);
cal.roll = 90; cal.grip_open = 130; cal.grip_close = 75;
cal.dr = -24; cal.dz = -15;
end
