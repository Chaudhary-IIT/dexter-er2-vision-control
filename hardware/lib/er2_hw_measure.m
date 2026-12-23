function [q, P, ok, img] = er2_hw_measure(cam, M, cfg, P, nav)
% Joint angles averaged over nav frames (use nav > 1 only at rest).
if nargin < 5, nav = 1; end
qs = zeros(numel(cfg.ch), nav); ok = true;
for k = 1:nav
    img = cam.grab();
    [P, found] = er2_marker_find(img, M, P);
    ok = ok && found;
    qs(:, k) = er2_marker_angles(P, cfg);
end
q = mean(qs, 2);
end
