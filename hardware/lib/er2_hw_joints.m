function [j, beta] = er2_hw_joints(P, cal, phi)
% Calibrated [shoulder elbow wrist] angles (deg) from the four markers.
%   beta  elevation of upper arm, forearm and gripper above the horizontal
%   phi   base angle; the camera sees horizontal lengths shortened by cos(phi)
if nargin < 3, phi = 0; end
dx = diff(P(:, 1)); dy = -diff(P(:, 2));
xr =  cosd(cal.tilt) * dx + sind(cal.tilt) * dy;
yr = -sind(cal.tilt) * dx + cosd(cal.tilt) * dy;
beta = atan2d(yr * cosd(phi), cal.fwd * xr);
beta(3) = beta(3) + cal.delta3;             % fingers vs. marker line
j = mod([beta(1); diff(beta)] + 180, 360) - 180;
end
