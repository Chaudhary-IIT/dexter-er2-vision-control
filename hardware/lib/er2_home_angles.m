function j = er2_home_angles(cal)
j = [cal.joint.a]' + 90 * [cal.joint.b]';
end
