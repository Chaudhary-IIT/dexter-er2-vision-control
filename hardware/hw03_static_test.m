% Static command -> angle curve of one joint, stepped up and down: gain, offset
% and gear hysteresis.
J = 1;                        % 1 shoulder, 2 elbow, 3 wrist pitch
levels = [0 5 10 15 20 15 10 5 0 -5 -10 -15 -20 -15 -10 -5 0]';

C = er2_load_config();
ch = C.cfg.ch(J);
arm = er2_hw_open(C.PORT); cam = er2_cam_open();
er2_hw_send(arm, 90 * ones(1, 6), 20); er2_hw_hold(arm, 3);
P = C.P0; Y = zeros(size(levels));
for i = 1:numel(levels)
    cmd = nan(1, 6); cmd(ch) = 90 + levels(i);
    er2_hw_send(arm, cmd, 30); er2_hw_hold(arm, 2);
    [q, P, ok] = er2_hw_measure(cam, C.M, C.cfg, P, 15);
    Y(i) = q(J);
    if ~ok, warning('markers lost at %+d', levels(i)); end
end
er2_hw_send(arm, 90 * ones(1, 6), 20);
cam.close(); er2_hw_close(arm);

c = polyfit(levels, Y, 1);
up = [true; diff(levels) > 0];
fprintf('ch%d: gain %.3f, offset %.2f deg\n', ch, c);

name = fullfile('hw_results', sprintf('static_ch%d', ch));
if ~exist('hw_results', 'dir'), mkdir('hw_results'); end
writematrix([levels, Y], [name '.csv']);
figure('Name', 'Static curve');
plot(levels(up), Y(up), 'o-', levels(~up), Y(~up), 's--', levels, polyval(c, levels), 'k:'); grid on;
xlabel('command (deg from home)'); ylabel('measured angle (deg)');
legend('increasing', 'decreasing', 'line fit', 'Location', 'best');
exportgraphics(gcf, [name '.png'], 'Resolution', 200);
