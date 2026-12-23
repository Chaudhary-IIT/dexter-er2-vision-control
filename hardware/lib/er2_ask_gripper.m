function cal = er2_ask_gripper(arm, cal)
% Try gripper commands until the right open and closed values are known.
cal.roll = er2_ask('Wrist roll command', cal.roll);
while true
    g = er2_ask('Gripper command to try (Enter = done)', NaN);
    if isnan(g), break; end
    er2_hw_send(arm, [NaN NaN NaN NaN cal.roll g], 30); er2_hw_hold(arm, 1.5);
end
cal.grip_open  = er2_ask('Gripper OPEN command', cal.grip_open);
cal.grip_close = er2_ask('Gripper CLOSED command (firm, servo not buzzing)', cal.grip_close);
end
