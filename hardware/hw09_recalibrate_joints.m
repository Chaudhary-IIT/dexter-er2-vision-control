% Redo only the camera part of the calibration after the camera or a marker has
% moved. Geometry, base fit and gripper values are kept (about 5 minutes).
C = er2_load_config();
K = load('er2_cal.mat'); cal = K.cal;
home = [90 90 90 90 cal.roll cal.grip_close];

arm = er2_hw_open(C.PORT); cam = er2_cam_open();
er2_hw_send(arm, home, 20); er2_hw_hold(arm, 3);
P = C.P0;
for i = 1:10, [P, ok] = er2_marker_find(cam.grab(), C.M, P); end
if ~ok, cam.close(); er2_hw_close(arm); error('Markers not found, run hw02_marker_setup first.'); end
cal = er2_camera_geometry(cam.grab(), P, cal);
cal = er2_joint_sweep(arm, cam, C.M, P, cal, home);
cam.close(); er2_hw_close(arm);

copyfile('er2_cal.mat', 'er2_cal_before_recal.mat');
save('er2_cal.mat', 'cal');
disp('Taught points belong to the old calibration: run er2_corr_reset and teach again.');
