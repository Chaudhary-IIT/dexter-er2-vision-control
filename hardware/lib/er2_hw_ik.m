function [cmd, j, phi, ok, msg] = er2_hw_ik(p, cal, pitches)
% Servo commands that put the fingertip at p = [x y z] (mm).
%
% Tries gripper pitches from straight down to slightly above horizontal, drops
% the ones outside the joint limits or with elbow/wrist too close to the table,
% and keeps the best trade-off between centred joints and a steep gripper.
%   cmd  1x6 commands (roll and gripper left NaN)
%   j    [shoulder elbow wrist] angles, phi  base angle (deg)
if nargin < 3, pitches = -90:5:10; end
L = er2_hw_limits();
cmd = nan(1, 6); j = nan(3, 1); ok = false; best = Inf;
msg = 'out of reach';

phi = atan2d(p(2), p(1));
r = hypot(p(1), p(2)) - cal.dr;
z = p(3) - cal.dz;
c1 = (phi - cal.base.a) / cal.base.b;
if c1 < L.min(1) || c1 > L.max(1)
    msg = sprintf('base angle %.0f deg outside limits', phi);
    return
end

for pitch = pitches
    rw = r - cal.L3 * cosd(pitch);
    zw = z - cal.L3 * sind(pitch);
    dz = zw - cal.H;
    ce = (rw^2 + dz^2 - cal.L1^2 - cal.L2^2) / (2 * cal.L1 * cal.L2);
    if abs(ce) > 1, continue; end
    elbow = -acosd(ce);                     % elbow-up branch
    shoulder = atan2d(dz, rw) - atan2d(cal.L2 * sind(elbow), cal.L1 + cal.L2 * cosd(elbow));
    q = mod([shoulder; elbow; pitch - shoulder - elbow] + 180, 360) - 180;
    c = (q' - [cal.joint(1:3).a]) ./ [cal.joint(1:3).b];

    if any(c < L.min(2:4) | c > L.max(2:4))
        if ~ok, msg = 'joint limits'; end
        continue
    end
    if cal.H + cal.L1 * sind(shoulder) < 30 || zw < 25
        if ~ok, msg = 'elbow or wrist too low'; end
        continue
    end
    cost = max(abs(c - 90)) + 0.3 * abs(pitch + 90);
    if cost < best
        best = cost; ok = true; j = q;
        cmd(1:4) = [c1, c];
        msg = sprintf('pitch %d deg, commands %s', pitch, mat2str(round([c1, c])));
    end
end
end
