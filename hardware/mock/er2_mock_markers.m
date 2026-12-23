function P = er2_mock_markers(y, cal)
% Pixel positions of the markers for y = [shoulder elbow wrist base] in deg.
px_per_mm = 0.72;
b = cumsum(y(1:3));
b(3) = b(3) - cal.delta3;
len = [cal.L1 cal.L2 147] * px_per_mm;      % the last marker is not at the fingertip
dx = cal.fwd * len .* cosd(b) * cosd(y(4));
dy = len .* sind(b);
xi = cosd(cal.tilt) * dx - sind(cal.tilt) * dy;
yi = sind(cal.tilt) * dx + cosd(cal.tilt) * dy;
P = [219 300; 219 + cumsum(xi)', 300 - cumsum(yi)'];
end
