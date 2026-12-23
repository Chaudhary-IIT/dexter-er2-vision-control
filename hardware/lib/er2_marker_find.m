function [P, ok, mask] = er2_marker_find(img, M, Pprev)
% Pixel positions of the coloured markers, in chain order.
%   M      marker setup from hw02_marker_setup
%   Pprev  Nx2 positions in the previous frame; returned unchanged if ok = false
%
% Normal frames: nearest blob to each previous position. After a fast move or a
% lost frame: start at the shoulder marker, which hardly moves, and walk along
% the arm using the known link lengths.
N = size(M.hsv, 1);
H = rgb2hsv(img);
mask = false(size(H, 1), size(H, 2));
for i = 1:N
    dh = abs(H(:, :, 1) - M.hsv(i, 1)); dh = min(dh, 1 - dh);
    mask = mask | (dh < M.htol & H(:, :, 2) > M.smin(i) & H(:, :, 3) > M.vmin(i));
end
mask = bwareaopen(mask & M.roi, M.amin);
s = regionprops(mask, 'Centroid');

P = Pprev; ok = false;
if numel(s) < N, return; end
C = reshape([s.Centroid], 2, [])';
D = sqrt((C(:, 1) - Pprev(:, 1)').^2 + (C(:, 2) - Pprev(:, 2)').^2);

[Pn, good] = track(C, D, Pprev, M.jump);
if good && links_ok(Pn, M.link), P = Pn; ok = true; return; end

[dm, j] = min(D(:, 1));
if dm > 2 * M.jump, return; end
[Pn, good] = walk_chain(C, j, M.link);
if good, P = Pn; ok = true; end
end

function [Pn, good] = track(C, D, Pprev, jump)
Pn = Pprev; good = true;
used = false(size(C, 1), 1);
[~, order] = sort(min(D, [], 1));
for i = order
    d = D(:, i); d(used) = Inf;
    [dm, j] = min(d);
    if dm > jump, good = false; return; end
    Pn(i, :) = C(j, :); used(j) = true;
end
end

function [Pn, good] = walk_chain(C, j, link)
N = numel(link) + 1;
Pn = zeros(N, 2); good = false;
used = false(size(C, 1), 1);
Pn(1, :) = C(j, :); used(j) = true;
for i = 2:N
    d = sqrt(sum((C - Pn(i - 1, :)).^2, 2));
    err = abs(d - link(i - 1)) / link(i - 1); err(used) = Inf;
    [e, j] = min(err);
    if e > 0.35, return; end
    Pn(i, :) = C(j, :); used(j) = true;
end
good = true;
end

function t = links_ok(P, link)
d = sqrt(sum(diff(P).^2, 2));
t = all(abs(d - link(:)) ./ link(:) < 0.35);
end
