function [p, pw] = er2_hw_fk(j, phi, cal)
% Fingertip p and wrist pivot pw (mm) for joint angles j and base angle phi.
% Origin on the table under the base axis: x forward, y left, z up.
b = cumsum(j(1:3));
rw = cal.L1 * cosd(b(1)) + cal.L2 * cosd(b(2)) + cal.dr;
zw = cal.H + cal.L1 * sind(b(1)) + cal.L2 * sind(b(2)) + cal.dz;
r = rw + cal.L3 * cosd(b(3));
z = zw + cal.L3 * sind(b(3));
p  = [r * cosd(phi),  r * sind(phi),  z];
pw = [rw * cosd(phi), rw * sind(phi), zw];
end
