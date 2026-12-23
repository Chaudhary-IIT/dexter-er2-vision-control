% Webcam view and frame rate. The control sample time (0.1 s) has to stay above
% the longest frame time.
cam = er2_cam_open();
img = cam.grab();
figure('Name', 'Camera view'); imshow(img);

N = 60; t = zeros(N, 1); t0 = tic;
for k = 1:N, cam.grab(); t(k) = toc(t0); end
cam.close();
dt = diff(t);
fprintf('%dx%d, frame time mean %.1f ms, max %.1f ms (%.0f fps)\n', size(img, 2), size(img, 1), ...
        1e3 * mean(dt), 1e3 * max(dt), 1 / mean(dt));
