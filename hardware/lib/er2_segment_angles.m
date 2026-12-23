function rel = er2_segment_angles(P)
% Image angle of each link relative to the previous one (deg, y axis up).
seg = atan2d(-diff(P(:, 2)), diff(P(:, 1)));
rel = [seg(1); diff(seg)];
end
