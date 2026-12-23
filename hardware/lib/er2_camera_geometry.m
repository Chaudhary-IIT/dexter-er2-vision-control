function cal = er2_camera_geometry(img, P, cal)
% Two mouse steps: camera roll from a horizontal edge, and the angle between the
% gripper marker and the real fingertip.
f = figure('Name', 'Camera level'); imshow(img);
title('Click two points on a truly horizontal line');
[x, y] = ginput(2); close(f);
cal.tilt = atan2d(-(y(2) - y(1)), x(2) - x(1));
if abs(cal.tilt) > 90, cal.tilt = cal.tilt - 180 * sign(cal.tilt); end

f = figure('Name', 'Fingertip'); imshow(img); hold on;
plot(P(:, 1), P(:, 2), 'g+-', 'LineWidth', 1.5);
title('Click the tip of the closed gripper');
[x, y] = ginput(1); close(f);
tip = [x y];

ang = @(v) atan2d(-sind(cal.tilt) * v(1) - cosd(cal.tilt) * v(2), cal.fwd * (cosd(cal.tilt) * v(1) - sind(cal.tilt) * v(2)));
cal.delta3 = mod(ang(tip - P(3, :)) - ang(P(4, :) - P(3, :)) + 180, 360) - 180;
cal.tip_px = norm(tip - P(3, :));
fprintf('Camera roll %.2f deg, fingers %.1f deg off the marker line\n', cal.tilt, cal.delta3);
end
