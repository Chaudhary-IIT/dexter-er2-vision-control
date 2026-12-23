function plot_design(P, D, ctrl, out)
[col, grey] = er2_plot_style();
an = ctrl.analysis;
ring = linspace(0, 2 * pi, 200);

fig = figure('Position', [50 50 760 280]);
for i = 1:5
    s = ctrl.sweep{i}; kd = ctrl.final.Kd(i); ki = ctrl.final.Ki(i);
    subplot(1, 2, 1); hold on;
    plot(s(:, 1) * 1000, s(:, 3), 'o-', 'Color', col(i, :), 'MarkerSize', 4);
    plot(kd * 1000, ki, 'o', 'Color', col(i, :), 'MarkerSize', 10, 'LineWidth', 1.6, 'HandleVisibility', 'off');
    subplot(1, 2, 2); hold on;
    plot(s(:, 1) * 1000, s(:, 4), 'o-', 'Color', col(i, :), 'MarkerSize', 4);
end
subplot(1, 2, 1); xlabel('K_d (\times10^{-3} s)'); ylabel('largest admissible K_i (1/s)');
title('Disturbance rejection gained by D'); legend(P.names, 'Box', 'off', 'FontSize', 7, 'Location', 'northwest');
subplot(1, 2, 2); plot(xlim, D.NOISE_BUDGET * [1 1], '--', 'Color', grey);
xlabel('K_d (\times10^{-3} s)'); ylabel('\sigma_u from sensor noise (deg)'); title('Noise cost of D');
er2_savefig(fig, fullfile(out.figures, 'F04_kd_tradeoff.png'));

fig = figure('Position', [50 50 760 520]);
for i = 1:5
    a = an.final(i);
    subplot(2, 1, 1); semilogx(a.w, 20 * log10(a.mag), 'Color', col(i, :)); hold on;
    plot(a.wc, 0, 'o', 'Color', col(i, :), 'MarkerSize', 4, 'HandleVisibility', 'off');
    subplot(2, 1, 2); semilogx(a.w, a.ph, 'Color', col(i, :)); hold on;
end
subplot(2, 1, 1); ylim([-60 50]); ylabel('|L| (dB)'); legend(P.names, 'Location', 'northeast', 'Box', 'off');
title('Final design: open-loop frequency response');
subplot(2, 1, 2); ylim([-540 -45]); ylabel('phase (deg)'); xlabel('\omega (rad/s)');
er2_savefig(fig, fullfile(out.figures, 'F05_bode_final.png'));

fig = figure('Position', [50 50 460 420]); hold on;
plot(-1 + cos(ring) / D.MS_MAX, sin(ring) / D.MS_MAX, '--', 'Color', grey, 'LineWidth', 0.9);
for i = 1:5, plot(real(an.final(i).L), imag(an.final(i).L), 'Color', col(i, :)); end
plot(-1, 0, 'kx', 'MarkerSize', 8);
axis equal; xlim([-2.2 1]); ylim([-2.2 1]); xlabel('Re L'); ylabel('Im L');
legend([{'Ms = 1.4 circle'}, P.names], 'Location', 'southeast', 'Box', 'off', 'FontSize', 7);
title('Nyquist close-up (final)');
er2_savefig(fig, fullfile(out.figures, 'F06_nyquist_final.png'));

fig = figure('Position', [50 50 760 360]);
kinds = {'initial', 'final'};
for k = 1:2
    subplot(1, 2, k); hold on;
    plot(cos(ring), sin(ring), 'Color', grey, 'LineWidth', 0.8);
    for i = 1:5
        p = an.(kinds{k})(i).poles;
        plot(real(p), imag(p), 'x', 'Color', col(i, :), 'MarkerSize', 7);
    end
    axis equal; xlim([-1.1 1.1]); ylim([-1.1 1.1]); xlabel('Re z'); ylabel('Im z');
    title([kinds{k} ' design: closed-loop poles']);
end
er2_savefig(fig, fullfile(out.figures, 'F07_poles.png'));
end
