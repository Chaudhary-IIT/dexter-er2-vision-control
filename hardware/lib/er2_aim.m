function [cmd, j, ok, msg, aim] = er2_aim(p, cal)
% IK for the true point p, shifted by the learned correction map if there is one.
aim = p(:)';
if exist('er2_corr_model.mat', 'file')
    K = load('er2_corr_model.mat');
    aim = aim + [er2_corr_features(aim, K.M.kind, K.M.x0) * K.M.Wxy, K.M.wz];
end
[cmd, j, ~, ok, msg] = er2_hw_ik(aim, cal);
end
