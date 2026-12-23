function [num, den] = er2_ctrl_tf(Kp, Ki, Tf, Ts, Kd)
% C(z) = F(z) * (Kp + Ki*Ts/(z-1) + Kd*(z-1)/(Ts*z)),  F(z) = (1-a)z/(z-a)
if nargin < 5, Kd = 0; end
a = Tf / (Tf + Ts);
nPID = Kp * Ts * [1 -1 0] + Ki * Ts * Ts * [0 1 0] + Kd * [1 -2 1];
dPID = Ts * [1 -1 0];
nF = [1 - a, 0];
dF = [1, -a];
num = conv(nF, nPID);
den = conv(dF, dPID);
end
