% Open-loop step test of one joint, logged at camera frame rate.
J   = 1;                      % 1 shoulder, 2 elbow, 3 wrist pitch
VEL = 180;                    % card speed byte, 180 = fastest
SEQ = [0 1.5; 10 2.5; 0 2.5; 20 2.5; 0 2.5; -10 2.5; 0 2.5; -20 2.5; 0 2.5];    % [level (deg), hold (s)]

C = er2_load_config();
ch = C.cfg.ch(J);
arm = er2_hw_open(C.PORT); cam = er2_cam_open();
er2_hw_send(arm, 90 * ones(1, 6), 20); er2_hw_hold(arm, 3);
[~, P] = er2_hw_measure(cam, C.M, C.cfg, C.P0, 5);

tsw = [0; cumsum(SEQ(:, 2))];
nmax = ceil(tsw(end) * 60);
t = nan(nmax, 1); y = t; okv = t;
tsent = zeros(size(SEQ, 1), 1);
seg = 0; k = 0; tlast = 0; t0 = tic;
while toc(t0) < tsw(end)
    s = find(toc(t0) >= tsw(1:end - 1), 1, 'last');
    if s ~= seg
        seg = s; cmd = nan(1, 6); cmd(ch) = 90 + SEQ(s, 1);
        er2_hw_send(arm, cmd, VEL);
        tsent(s) = toc(t0); tlast = tsent(s);
    elseif toc(t0) - tlast > 0.2
        er2_hw_send(arm); tlast = toc(t0);
    end
    img = cam.grab(); k = k + 1; t(k) = toc(t0);
    [P, okv(k)] = er2_marker_find(img, C.M, P);
    q = er2_marker_angles(P, C.cfg);
    y(k) = q(J);
end
er2_hw_send(arm, 90 * ones(1, 6), 20);
cam.close(); er2_hw_close(arm);

t = t(1:k); y = y(1:k); okv = okv(1:k);
tsent(1) = 0;
u = SEQ(arrayfun(@(x) find(x >= tsent, 1, 'last'), t), 1);
fprintf('%d frames in %.1f s, markers lost in %d\n', k, t(end), sum(~okv));

name = fullfile('hw_results', sprintf('step_ch%d_v%d', ch, VEL));
if ~exist('hw_results', 'dir'), mkdir('hw_results'); end
writetable(table(t, u, y, okv), [name '.csv']);
writematrix([tsent, SEQ(:, 1)], [name '_events.csv']);
figure('Name', 'Step test'); stairs(t, u, 'k'); hold on; plot(t, y, '.-'); grid on;
xlabel('t (s)'); ylabel('deg from home'); legend('command', 'measured');
exportgraphics(gcf, [name '.png'], 'Resolution', 200);
