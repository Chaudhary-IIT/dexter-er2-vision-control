function er2_hw_send(H, ang, vel)
% Set the servo commands (0..180, 90 = home), clamped to er2_hw_limits.
%   er2_hw_send(H, ang, vel)  ang: 1x6, NaN keeps a channel; vel: 1..180
%   er2_hw_send(H)            repeat the last command
%   er2_hw_send([])           forget the stored command (all channels home)
persistent A V
if isempty(A) || isempty(H), A = 90 * ones(1, 6); V = 20 * ones(1, 6); end
if isempty(H), return; end
if nargin > 1
    if nargin < 3, vel = 20; end
    L = er2_hw_limits();
    for c = find(~isnan(ang(:)'))
        A(c) = round(min(max(ang(c), L.min(c)), L.max(c)));
        V(c) = round(min(max(vel, 1), 180));
    end
end
for c = 1:6
    H.angle{c}.Value = int32(A(c));
    H.speed{c}.Value = int32(max(20, V(c)));
end
end
