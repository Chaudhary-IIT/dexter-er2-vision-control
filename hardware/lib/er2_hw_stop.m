function S = er2_hw_stop(S)
% Return home slowly, gripper unchanged, and release arm and camera.
try
    er2_hw_send(S.arm, [90 90 90 90 S.cal.roll S.cmd(6)], 20);
    er2_hw_hold(S.arm, 3);
catch e
    disp(e.message);
end
S.cam.close();
er2_hw_close(S.arm);
end
