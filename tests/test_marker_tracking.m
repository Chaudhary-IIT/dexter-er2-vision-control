function test_marker_tracking()
% Markers are found with sub-pixel accuracy, re-acquired after a jump that is
% larger than the tracking window, and a missing marker is reported.
cal = er2_mock_calibration();
M = struct('hsv', repmat([0.354 0.65 1], 4, 1), 'htol', 0.05, 'smin', 0.3 * ones(4, 1), ...
           'vmin', 0.5 * ones(4, 1), 'amin', 15, 'jump', 60, 'roi', true(480, 640));
home = er2_mock_markers([85 -3 -5 0], cal);
moved = er2_mock_markers([45 20 -40 0], cal);
M.link = sqrt(sum(diff(home).^2, 2));
assert(max(abs(moved(4, :) - home(4, :))) > M.jump);

[P, ok] = er2_marker_find(er2_mock_image(moved), M, home);
assert(ok && max(abs(P(:) - moved(:))) < 0.5);
[P, ok] = er2_marker_find(er2_mock_image(moved(1:3, :)), M, home);
assert(~ok && isequal(P, home));
end
