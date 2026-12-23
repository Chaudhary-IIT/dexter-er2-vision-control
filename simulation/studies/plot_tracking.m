function plot_tracking(P, S2, S3, r, out)
[col, grey] = er2_plot_style();
f = r.S2.final; o = r.S2.initial;

fig = figure('Position', [50 50 760 900]);
for i = 1:5
    subplot(5, 2, 2 * i - 1); hold on;
    plot(f.t, f.r(:, i), '--', 'Color', grey, 'LineWidth', 1);
    plot(o.t, o.theta(:, i), 'Color', col(2, :)); plot(f.t, f.theta(:, i), 'Color', col(1, :));
    ylabel({P.names{i}, '(deg)'});
    if i == 1, title('Joint angle'); legend({'reference', 'initial', 'final'}, 'Box', 'off', 'FontSize', 7); end
    subplot(5, 2, 2 * i); hold on;
    plot(o.t, o.r(:, i) - o.theta(:, i), 'Color', col(2, :));
    plot(f.t, f.r(:, i) - f.theta(:, i), 'Color', col(1, :));
    ylabel('error (deg)');
    if i == 1, title(sprintf('Tracking error (load step at %g s)', S2.tdist)); end
end
subplot(5, 2, 9); xlabel('time (s)'); subplot(5, 2, 10); xlabel('time (s)');
er2_savefig(fig, fullfile(out.figures, 'F08_S2_simultaneous.png'));

fig = figure('Position', [50 50 760 640]);
for i = 1:5
    subplot(5, 1, i); hold on;
    plot(f.t, f.v(:, i), 'Color', col(1, :)); plot(f.t, f.ff(:, i), '--', 'Color', grey, 'LineWidth', 1);
    ylabel(sprintf('J%d (deg)', i));
    if i == 1, title('S2: servo commands and their feedforward part'); legend({'command', 'feedforward'}, 'Box', 'off'); end
end
xlabel('time (s)');
er2_savefig(fig, fullfile(out.figures, 'F09_S2_commands.png'));

f = r.S3.final; o = r.S3.initial;
fig = figure('Position', [50 50 760 660]);
subplot(3, 1, 1); hold on;
for i = 1:5, plot(f.t, f.theta(:, i), 'Color', col(i, :)); end
for i = 1:5, plot(f.t, f.r(:, i), '--', 'Color', col(i, :), 'LineWidth', 1, 'HandleVisibility', 'off'); end
yl = ylim;
plot(S3.tgrasp * [1 1], yl, ':', S3.tdrop * [1 1], yl, ':', 'Color', grey, 'HandleVisibility', 'off');
ylabel('angle (deg)'); legend(P.names, 'Box', 'off', 'FontSize', 7);
title('S3 pick-and-place (payload carried between the dotted lines)');
subplot(3, 1, 2); hold on;
for i = 1:5, plot(f.t, f.r(:, i) - f.theta(:, i), 'Color', col(i, :)); end
ylabel('error (deg)');
subplot(3, 1, 3); hold on;
plot(o.t, er2_ee_error(P, o), 'Color', col(2, :)); plot(f.t, er2_ee_error(P, f), 'Color', col(1, :));
ylabel('tool-tip error (mm)'); xlabel('time (s)'); legend({'initial', 'final'}, 'Box', 'off');
er2_savefig(fig, fullfile(out.figures, 'F10_S3_pickplace.png'));
end
