function er2_cam_test()
% Does the camera still see all markers, and does the calibration still hold?
% Nothing moves. Run with the arm at home.
C = er2_load_config();
cam = er2_cam_open();
P = C.P0; n = 30; found = 0;
for i = 1:n
    img = cam.grab();
    [P, ok, mask] = er2_marker_find(img, C.M, P);
    found = found + ok;
end
cam.close();

figure('Name', 'Marker check', 'Position', [50 50 1200 450]);
subplot(1, 2, 1); imshow(img); hold on;
plot(P(:, 1), P(:, 2), 'm+-', 'LineWidth', 2, 'MarkerSize', 14);
plot(C.P0(:, 1), C.P0(:, 2), 'co', 'MarkerSize', 10);
title(sprintf('found in %d of %d frames (cyan = position at setup)', found, n));
subplot(1, 2, 2); imshow(mask); title('colour mask');

fprintf('Markers found in %d of %d frames\n', found, n);
if found < 0.9 * n
    fprintf(2, 'Not reliable. Check the view and the light, then run hw02_marker_setup.\n');
elseif exist('er2_cal.mat', 'file')
    K = load('er2_cal.mat');
    d = max(abs(er2_hw_joints(P, K.cal, 0) - er2_home_angles(K.cal)));
    fprintf('Home angles differ from the calibration by at most %.1f deg\n', d);
    if d > 8, fprintf(2, 'Camera or marker has moved: run hw09_recalibrate_joints.\n'); end
end
end
