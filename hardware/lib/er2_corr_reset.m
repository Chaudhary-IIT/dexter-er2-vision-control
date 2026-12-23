function er2_corr_reset()
% Forget the taught points and the correction map (needed after recalibration).
for f = {'er2_corr_points.mat', 'er2_corr_model.mat'}
    if exist(f{1}, 'file'), delete(f{1}); end
end
end
