function er2_grip_setup()
% Find the wrist roll and the gripper open/closed commands, store in er2_cal.mat.
C = er2_load_config();
K = load('er2_cal.mat'); cal = K.cal;
arm = er2_hw_open(C.PORT);
cleanup = onCleanup(@() er2_hw_close(arm));
er2_hw_send(arm, 90 * ones(1, 6), 20); er2_hw_hold(arm, 2);
cal = er2_ask_gripper(arm, cal);
er2_hw_send(arm, [90 90 90 90 cal.roll cal.grip_close], 20); er2_hw_hold(arm, 2);
save('er2_cal.mat', 'cal');
end
