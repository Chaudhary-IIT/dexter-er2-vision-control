function T = er2_targets(cal)
% The five crosses of the target sheet. Rows of D: distance from the sheet's top
% edge and offset from its centre line (mm, arm's left positive).
D = [40   0
     55  50
     55 -50
     80  25
     80 -30];
corr = zeros(5, 2);
if exist('er2_target_corr.mat', 'file')
    Q = load('er2_target_corr.mat');
    corr = Q.corr;
end
for i = 1:size(D, 1)
    T(i).name = sprintf('P%d', i);
    T(i).xy0 = [cal.R0 + D(i, 1), D(i, 2)];     % the cross
    T(i).xy = T(i).xy0 + corr(i, :);            % where the arm aims
end
end
