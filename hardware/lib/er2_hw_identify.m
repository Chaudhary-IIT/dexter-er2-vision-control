function mdl = er2_hw_identify(csvfile, showplot)
% Fit an FOPDT model to a logged step test (grid on L and tau, least squares on
% K and offset). Uses the exact send times in <file>_events.csv and only the
% frames in which every marker was found.
if nargin < 2, showplot = true; end
T = readtable(csvfile);
E = readmatrix(strrep(csvfile, '.csv', '_events.csv'));
s = E(:, 1); level = E(:, 2);
du = [level(1); diff(level)];
t = T.t(T.okv == 1); y = T.y(T.okv == 1);
spread = norm(y - mean(y));

b = grid_fit(t, y, s, du, 0:0.02:0.8, 0:0.02:1.2);
near = -0.02:0.002:0.02;
mdl = grid_fit(t, y, s, du, max(b.L + near, 0), max(b.tau + near, 0));
mdl.fit = 100 * (1 - sqrt(mdl.sse) / spread);
mdl.M0 = grid_fit(t, y, s, du, 0:0.002:0.8, 0);
mdl.M0.fit = 100 * (1 - sqrt(mdl.M0.sse) / spread);
mdl.peak_speed = max(abs(gradient(movmean(y, 3), t)));
fprintf('%s: K = %.3f, L = %.0f ms, tau = %.0f ms, fit %.1f %% (pure delay %.1f %%)\n', ...
        csvfile, mdl.K, 1e3 * mdl.L, 1e3 * mdl.tau, mdl.fit, mdl.M0.fit);

if showplot
    figure('Name', csvfile);
    plot(T.t, T.y, '.', 'Color', [0.6 0.6 0.6]); hold on; grid on;
    plot(t, er2_hw_fopdt(t, s, du, mdl), 'b-', 'LineWidth', 1.2);
    stairs([s; T.t(end)], [level; level(end)], 'k--');
    xlabel('t (s)'); ylabel('deg from home');
    legend('camera', sprintf('FOPDT, %.1f %%', mdl.fit), 'command', 'Location', 'best');
    title(sprintf('K = %.2f, L = %.0f ms, \\tau = %.0f ms', mdl.K, 1e3 * mdl.L, 1e3 * mdl.tau));
    exportgraphics(gcf, strrep(csvfile, '.csv', '_fit.png'), 'Resolution', 200);
end
end

function best = grid_fit(t, y, s, du, Lg, taug)
best = struct('K', 0, 'L', 0, 'tau', 0, 'c', 0, 'sse', Inf);
for L = Lg
    for tau = taug
        phi = er2_hw_fopdt(t, s, du, struct('K', 1, 'L', L, 'tau', tau, 'c', 0));
        A = [ones(size(t)), phi];
        th = A \ y;
        sse = sum((y - A * th).^2);
        if sse < best.sse, best = struct('K', th(2), 'L', L, 'tau', tau, 'c', th(1), 'sse', sse); end
    end
end
end
