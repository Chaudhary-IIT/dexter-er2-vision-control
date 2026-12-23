function plot_ablation(P, D, ctrl, runs, out)
% runs follows the case order of study_ablation (1 = all provisions on).
[col, grey] = er2_plot_style();
on = col(1, :); off = col(8, :);
ref = runs(1);
fig = figure('Position', [50 50 760 760]);

subplot(3, 2, 1); hold on;
plot(ref.S4.t, ref.S4.r(:, 1), '--', 'Color', grey, 'LineWidth', 1);
plot(runs(5).S4.t, runs(5).S4.theta(:, 1), 'Color', off); plot(ref.S4.t, ref.S4.theta(:, 1), 'Color', on);
title('(a) Saturation: J1 40 deg step'); ylabel('deg');
legend({'step ref', 'anti-windup OFF', 'final'}, 'Box', 'off', 'FontSize', 7);

subplot(3, 2, 2); hold on;
plot(runs(6).S4.t, runs(6).S4.theta(:, 4), 'Color', off); plot(ref.S4.t, ref.S4.theta(:, 4), 'Color', on);
plot(ref.S4.t, ref.S4.r(:, 4), '--', 'Color', grey, 'LineWidth', 1);
title('(b) Command rate limit: J4 40 deg step'); legend({'rate limit OFF', 'final'}, 'Box', 'off', 'FontSize', 7);

subplot(3, 2, 3); hold on;
plot(runs(4).S2.t, runs(4).S2.theta(:, 2) - 40, 'Color', off); plot(ref.S2.t, ref.S2.theta(:, 2) - 40, 'Color', on);
xlim([2.5 8]); ylim([-4 2.5]); title('(c) Gravity + load step: J2 position error'); ylabel('\theta - target (deg)');
legend({'integral OFF', 'final'}, 'Box', 'off', 'FontSize', 7);

subplot(3, 2, 4);
g = er2_joint_gains(ctrl.final, 2);
for kd = [0, g(3)]
    an = er2_analyse_joint([g(1:2), kd, g(4)], ctrl.M2{2}, P.Ts);
    c = off; if kd > 0, c = on; end
    semilogx(an.w, 20 * log10(abs(1 ./ (1 + an.L))), 'Color', c); hold on;
end
plot([0.1 157], 20 * log10(D.MS_MAX) * [1 1], '--', 'Color', grey); xlim([0.1 157]); ylim([-30 8]);
title('(d) Derivative: J2 sensitivity |S|'); ylabel('dB');
legend({'derivative OFF', 'final'}, 'Box', 'off', 'FontSize', 7);

subplot(3, 2, 5); hold on;
plot(runs(2).S2.t, runs(2).S2.v(:, 1), 'Color', off, 'LineWidth', 1); plot(ref.S2.t, ref.S2.v(:, 1), 'Color', on);
xlim([3 5]); ylim([59 61]); title('(e) Sensor noise: J1 command at rest'); xlabel('time (s)'); ylabel('deg');
legend({'filter OFF', 'final'}, 'Box', 'off', 'FontSize', 7);

subplot(3, 2, 6);
tip = @(o) max(er2_ee_error(P, o), 1e-3);
semilogy(ref.S3.t, tip(runs(7).S3), 'Color', off, 'LineWidth', 1); hold on;
semilogy(ref.S3.t, tip(runs(8).S3), 'Color', col(2, :));
semilogy(ref.S3.t, tip(ref.S3), 'Color', on);
ylim([0.1 400]); title('(f) Feedforward: S3 tool-tip error'); ylabel('mm'); xlabel('time (s)');
legend({'no FF', 'static FF', 'dynamic FF (final)'}, 'Box', 'off', 'FontSize', 7);
er2_savefig(fig, fullfile(out.figures, 'F11_ablations.png'));
end
