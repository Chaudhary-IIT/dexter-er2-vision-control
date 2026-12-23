function q = er2_marker_angles(P, cfg)
% Joint angles from the marker positions, 0 at home, same sign as the command.
rel = er2_segment_angles(P);
rel = mod(rel - cfg.home(:) + 180, 360) - 180;
q = cfg.sign(:) .* rel(1:numel(cfg.ch));
end
