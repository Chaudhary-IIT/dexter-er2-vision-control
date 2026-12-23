function [an, ng, dg, nc, dc] = er2_analyse_joint(g, model, Ts)
% Loop analysis for gains g = [Kp Ki Kd Tf] on one joint model.
[ng, dg] = er2_c2d_delay(model, Ts);
[nc, dc] = er2_ctrl_tf(g(1), g(2), g(4), Ts, g(3));
an = er2_loop_analysis(ng, dg, nc, dc, Ts);
end
