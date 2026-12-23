function plot_identification(P, id, out)
[col, grey] = er2_plot_style();
dots = [0.7 0.7 0.68];

fig = figure('Position', [50 50 760 900]);
order = {'M0', 'M1', 'M2'}; cc = [2 3 1];
for i = 1:5
    d = id.data{i}; f = id.fits{i};
    subplot(5, 1, i); hold on;
    stairs(d.t, d.u, '--', 'Color', grey, 'LineWidth', 1);
    plot(d.t, d.y, '.', 'Color', dots, 'MarkerSize', 5);
    for k = 1:3
        plot(d.t, er2_model_predict(order{k}, f.(order{k}), d.t, d.st, d.sd), 'Color', col(cc(k), :));
    end
    ylabel({P.names{i}, '(deg)'});
    legend({'command', 'measured', sprintf('M0 (%.1f%%)', f.M0.fit_est), sprintf('M1 (%.1f%%)', f.M1.fit_est), ...
        sprintf('M2 (%.1f%%)', f.M2.fit_est)}, 'Location', 'eastoutside', 'Box', 'off', 'FontSize', 7);
    if i == 1, title('Identification step tests and model fits'); end
end
xlabel('time (s)');
er2_savefig(fig, fullfile(out.figures, 'F02_identification.png'));

fig = figure('Position', [50 50 760 280]);
joints = [1 4];
for k = 1:2
    i = joints(k); d = id.data{i}; f = id.fits{i};
    subplot(1, 2, k); hold on;
    stairs(d.tl, d.ul, '--', 'Color', grey, 'LineWidth', 1);
    plot(d.tl, d.yl, '.', 'Color', dots, 'MarkerSize', 5);
    plot(d.tl, er2_model_predict('M2', f.M2, d.tl, d.sl, d.dl), 'Color', col(1, :));
    title(sprintf('%s: \\pm30 deg steps (fit %.1f%%)', P.names{i}, f.M2.fit_large));
    xlabel('time (s)'); ylabel('deg');
end
er2_savefig(fig, fullfile(out.figures, 'F03_validity_large_steps.png'));
end
