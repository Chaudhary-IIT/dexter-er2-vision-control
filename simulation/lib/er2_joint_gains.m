function g = er2_joint_gains(C, i)
g = [C.Kp(i), C.Ki(i), C.Kd(i), C.Tf(i)];
end
