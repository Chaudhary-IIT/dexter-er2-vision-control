function C = er2_load_config()
% Marker setup, port and home marker positions saved by hw02_marker_setup.
C = load('er2_hw_config.mat');
C.M.link = sqrt(sum(diff(C.P0).^2, 2));
end
