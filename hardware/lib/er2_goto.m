function S = er2_goto(S, cmd, j, T, dwell, label, grip)
% Move to the IK solution (cmd, j) with the gripper at 'grip'. The base has no
% feedback, so it always arrives from the same side: this takes up the gear
% slack the same way every time.
target = [cmd(1:4) S.cal.roll grip];
if abs(S.cmd(1) - target(1)) > 0.5 && S.cmd(1) > target(1) - S.o.BASEPRE + 1
    pre = target;
    pre(1) = max(target(1) - S.o.BASEPRE, 10);
    S = er2_hw_move(S, pre, j, T, 0.2, [label ' (base)']);
    T = S.o.BASET;
end
S = er2_hw_move(S, target, j, T, dwell, label);
end
