function er2_point_correct(out_mm, left_mm)
% Learn from the misses measured at P1..P5: the next run aims at cross - miss.
%   out_mm   how far the tip landed beyond each cross (short = negative)
%   left_mm  how far it landed to the arm's left (right = negative)
% Corrections add up over runs. er2_point_correct('reset') removes them.
f = 'er2_target_corr.mat';
if ischar(out_mm)
    if exist(f, 'file'), delete(f); end
    return
end
corr = zeros(5, 2); hist = {};
if exist(f, 'file'), load(f, 'corr', 'hist'); end
miss = [out_mm(:), left_mm(:)];
corr = corr - max(min(miss, 30), -30);
hist{end + 1} = miss;
save(f, 'corr', 'hist');
for i = 1:5, fprintf('  P%d: aim %+5.1f out, %+5.1f left (mm)\n', i, corr(i, :)); end
end
