% Learn the marker colours and the home position, then check sign, gain and
% cross-talk of every measured joint with a small probe move.
%
% Markers sit on the side of the arm in chain order: shoulder pivot, elbow
% pivot, wrist pivot, gripper. Camera side-on, 50-70 cm away, not to be moved
% afterwards.
CH = [2 3 4];                 % servo channels measured by the camera

arm = er2_hw_open();
cam = er2_cam_open();
er2_hw_send(arm, 90 * ones(1, 6), 20); er2_hw_hold(arm, 3);

%% Pick the markers
img = cam.grab();
fig = figure('Name', 'Markers'); imshow(img);
title('Click the marker centres from shoulder to gripper, then Enter');
[x, y] = ginput;
P0 = [x, y]; N = size(P0, 1);
if N ~= numel(CH) + 1, error('Expected %d markers, got %d.', numel(CH) + 1, N); end

H = rgb2hsv(img);
M.hsv = zeros(N, 3);
for i = 1:N
    r = max(1, round(y(i)) - 3):min(size(H, 1), round(y(i)) + 3);
    c = max(1, round(x(i)) - 3):min(size(H, 2), round(x(i)) + 3);
    px = reshape(H(r, c, :), [], 3);
    hue = atan2(mean(sin(2 * pi * px(:, 1))), mean(cos(2 * pi * px(:, 1))));   % circular mean
    M.hsv(i, :) = [mod(hue / (2 * pi), 1), mean(px(:, 2)), mean(px(:, 3))];
end
M.htol = 0.05;
M.smin = max(0.15, 0.6 * M.hsv(:, 2));
M.vmin = max(0.15, 0.5 * M.hsv(:, 3));
M.amin = 15;                  % smallest blob, px
M.jump = 60;                  % largest move between frames, px
M.link = sqrt(sum(diff(P0).^2, 2));

figure(fig); title('Drag a rectangle around the area the arm can reach');
rc = round(getrect(fig));
M.roi = false(size(H, 1), size(H, 2));
M.roi(max(1, rc(2)):min(end, rc(2) + rc(4)), max(1, rc(1)):min(end, rc(1) + rc(3))) = true;

[P, ok, mask] = er2_marker_find(img, M, P0);
figure('Name', 'Detection'); imshowpair(img, mask, 'montage'); hold on;
plot(P(:, 1), P(:, 2), 'g+-', 'MarkerSize', 14, 'LineWidth', 1.5);
if ~ok, error('Not all markers found. Improve the light or remove clutter and try again.'); end

%% Home angles and noise at rest
cfg.ch = CH;
Q = zeros(N - 1, 40);
for k = 1:40
    P = er2_marker_find(cam.grab(), M, P);
    Q(:, k) = er2_segment_angles(P);
end
cfg.home = mean(Q, 2);
cfg.sign = ones(numel(CH), 1);
cfg.noise_std = std(Q, 0, 2);
fprintf('Noise at rest (std, deg): %s\n', mat2str(cfg.noise_std', 3));

%% Probe: +10 on every channel. Row = joint moved, column = joint measured
XT = zeros(numel(CH));
for j = 1:numel(CH)
    cmd = nan(1, 6); cmd(CH(j)) = 100;
    er2_hw_send(arm, cmd, 20); er2_hw_hold(arm, 2.5);
    [q, P] = er2_hw_measure(cam, M, cfg, P, 15);
    cmd(CH(j)) = 90;
    er2_hw_send(arm, cmd, 20); er2_hw_hold(arm, 2.5);
    [~, P] = er2_hw_measure(cam, M, cfg, P, 5);
    if abs(q(j)) < 3
        cam.close(); er2_hw_close(arm);
        error('Channel %d moved only %.1f deg: arm not connected or marker lost.', CH(j), q(j));
    end
    cfg.sign(j) = sign(q(j));
    XT(j, :) = q';
end
disp('Cross-talk (deg):'); disp(XT);
if any(abs(XT(~eye(numel(CH)))) > 1.5)
    warning('Cross-talk above 1.5 deg: a marker is probably not on its pivot.');
end

P0 = P; PORT = arm.port;
save('er2_hw_config.mat', 'M', 'cfg', 'P0', 'PORT', 'XT');
cam.close(); er2_hw_close(arm);
