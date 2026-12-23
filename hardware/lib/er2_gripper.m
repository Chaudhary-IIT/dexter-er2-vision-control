function S = er2_gripper(S, grip, j, T, dwell, label)
% Open or close the gripper with the arm frozen where it is.
S.hold = true;
S = er2_hw_move(S, [NaN NaN NaN NaN S.cal.roll grip], j, T, dwell, label);
S.hold = false;
end
