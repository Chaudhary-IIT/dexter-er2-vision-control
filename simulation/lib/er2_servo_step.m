function [th, om] = er2_servo_step(th, om, ud, d, P, h)
% One RK4 step of the five coupled servos.
[k1t, k1o] = rates(th, om, ud, d, P);
[k2t, k2o] = rates(th + 0.5 * h * k1t, om + 0.5 * h * k1o, ud, d, P);
[k3t, k3o] = rates(th + 0.5 * h * k2t, om + 0.5 * h * k2o, ud, d, P);
[k4t, k4o] = rates(th + h * k3t, om + h * k3o, ud, d, P);
th = th + h / 6 * (k1t + 2 * k2t + 2 * k3t + k4t);
om = om + h / 6 * (k1o + 2 * k2o + 2 * k3o + k4o);
end

function [dth, dom] = rates(th, om, ud, d, P)
es = ud - th;
dz = max(es - P.db, 0) + min(es + P.db, 0);
duty = min(max(P.kps .* dz, -1), 1);
gravity = P.Gg * sin((P.S * th) * pi / 180);
dth = om;
dom = (P.wnl .* duty - om + gravity + P.Kc * om + d) ./ P.taum;
end
