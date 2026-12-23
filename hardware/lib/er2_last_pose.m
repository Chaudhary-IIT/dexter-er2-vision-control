function [j, phi, fb] = er2_last_pose(S, label)
% Mean joint angles, base angle and feedback fraction over the last 0.5 s of the
% log, or of the last segment with the given label.
if nargin < 2, m = (1:numel(S.log.t))'; else, m = find(strcmp(S.log.label, label)); end
m = m(max(1, end - round(0.5 / S.Ts) + 1):end);
j = mean(S.log.j(m, :), 1)';
phi = mean(S.log.phi(m));
fb = mean(S.log.fb(m));
end
