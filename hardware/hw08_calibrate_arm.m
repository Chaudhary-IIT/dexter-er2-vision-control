% Full arm calibration: geometry, camera orientation, command -> angle maps and
% gripper. Needs a ruler and the target sheet taped in front of the arm. Run
% section by section. Result: er2_cal.mat.

%% 1. Geometry and camera
C = er2_load_config(); M = C.M;
home = 90 * ones(1, 6);
cal = struct();
cal.L1 = er2_ask('L1 shoulder pivot - elbow pivot (mm)');
cal.L2 = er2_ask('L2 elbow pivot - wrist pivot (mm)');
cal.L3 = er2_ask('L3 wrist pivot - closed fingertips (mm)');
cal.H  = er2_ask('H  table - shoulder pivot (mm)');
cal.R0 = er2_ask('R0 base axis - top edge of the sheet (mm)');
side = input('Is the front of the arm on the left or right of the image? [L/R]: ', 's');
cal.fwd = 1;
if upper(side(1)) == 'L', cal.fwd = -1; end

arm = er2_hw_open(C.PORT); cam = er2_cam_open();
er2_hw_send(arm, home, 20); er2_hw_hold(arm, 3);
P = C.P0;
for i = 1:5, P = er2_marker_find(cam.grab(), M, P); end
cal = er2_camera_geometry(cam.grab(), P, cal);

% the ruler and the camera must agree on the link proportions
px = [norm(P(2, :) - P(1, :)), norm(P(3, :) - P(2, :)), cal.tip_px];
ratio = (px / px(1)) ./ ([cal.L1 cal.L2 cal.L3] / cal.L1);
if any(abs(ratio - 1) > 0.2)
    error('Lengths do not match the camera. It suggests L2 = %.0f and L3 = %.0f mm for L1 = %.0f mm.', cal.L1 * px(2:3) / px(1), cal.L1);
end

%% 2. Shoulder, elbow and wrist pitch
[cal, data] = er2_joint_sweep(arm, cam, M, P, cal, home);

%% 3. Base angle, reach and height, measured on the sheet
% The arm reaches over the sheet at five base commands under camera feedback.
% dr and dz absorb what the model misses (sag, small length errors).
cam.close(); er2_hw_close(arm);
cal.base = struct('a', 90, 'b', -1);
cal.roll = 90; cal.grip_open = 90; cal.grip_close = 90;
cal.dr = 0; cal.dz = 0;
if ~er2_sheet_check(cal, [15 20 70 90]), error('Move the sheet, update cal.R0 and run this section again.'); end

z_reach = 80;
for r_reach = cal.R0 + (30:5:220)
    ok = false(1, 3);
    for q = 1:3, [~, ~, ~, ok(q)] = er2_hw_ik([r_reach + 10 * (q - 2), 0, z_reach], cal); end
    if all(ok), break; end
end
if ~all(ok), error('No reach pose over the sheet, check the geometry.'); end
[cmd, j] = er2_hw_ik([r_reach, 0, z_reach], cal);
save('er2_cal.mat', 'cal');

o = er2_motion_options(); o.SLEW = 25;
S = er2_hw_start(o);
bc = 70:10:110; phi = nan(1, 5); r = nan(1, 5); h = nan(1, 5);
disp('Measure below the fingertip: d from the sheet edge, y from the centre line (left +), h above the paper.');
for i = 1:5
    cmd(1) = bc(i);
    S = er2_hw_move(S, cmd, j, 6, 2.5, sprintf('base %d', bc(i)));
    d = er2_ask(sprintf('base %d: d (mm)', bc(i)), NaN);
    y = er2_ask(sprintf('base %d: y (mm)', bc(i)), NaN);
    h(i) = er2_ask(sprintf('base %d: h (mm)', bc(i)), NaN);
    phi(i) = atan2d(y, cal.R0 + d);
    r(i) = hypot(cal.R0 + d, y);
end
er2_hw_stop(S);

good = ~isnan(phi);
c = polyfit(bc(good), phi(good), 1);
cal.base = struct('a', c(2), 'b', c(1), 'data', [bc', phi', r', h']);
cal.dr = median(r(good)) - r_reach;
cal.dz = median(h(~isnan(h))) - z_reach;
fprintf('base: angle = %.2f + %.4f*cmd, dr %+.1f mm, dz %+.1f mm\n', c(2), c(1), cal.dr, cal.dz);
er2_sheet_check(cal, [15 20 70 90]);

%% 4. Gripper, save, plot
arm = er2_hw_open(C.PORT);
cal.grip_open = 150; cal.grip_close = 60;
cal = er2_ask_gripper(arm, cal);
er2_hw_send(arm, home, 20); er2_hw_hold(arm, 2);
er2_hw_close(arm);
save('er2_cal.mat', 'cal');

if ~exist('hw_results', 'dir'), mkdir('hw_results'); end
names = {'base', 'shoulder', 'elbow', 'wrist pitch'};
figure('Name', 'Servo calibration', 'Position', [50 50 1400 380]);
subplot(1, 4, 1); plot(bc, phi, 'o', bc, polyval(c, bc), 'k--'); grid on; title('base');
for k = 1:3
    subplot(1, 4, k + 1);
    X = data{k}(:, 1);
    plot(X, data{k}(:, k + 1), 'o-', X, cal.joint(k).a + cal.joint(k).b * X, 'k--'); grid on;
    title(sprintf('%s, hysteresis %.1f deg', names{k + 1}, cal.joint(k).hyst));
end
for k = 1:4, subplot(1, 4, k); xlabel('command'); ylabel('angle (deg)'); end
exportgraphics(gcf, fullfile('hw_results', 'calibration.png'), 'Resolution', 200);
T = table(names', (1:4)', [cal.base.a; [cal.joint.a]'], [cal.base.b; [cal.joint.b]'], [NaN; [cal.joint.hyst]'], [NaN; [cal.joint.rms]'], ...
    'VariableNames', {'joint', 'channel', 'offset_deg', 'slope_deg_per_cmd', 'hysteresis_deg', 'rms_fit_deg'});
disp(T);
writetable(T, fullfile('hw_results', 'calibration.csv'));
