function P = er2_params()
% Virtual Dexter ER2: plant constants, sensor/actuator limits and geometry.
% Joint order: base, shoulder, elbow, wrist pitch, wrist roll. Angles in deg.
%
%   es   = ud - theta                          (ud: delayed, quantised command)
%   duty = sat(kps * deadzone(es, db))
%   taum * dw/dt = wnl*duty - w + gravity(theta) + Kc*w + load

P.names = {'J1 Base', 'J2 Shoulder', 'J3 Elbow', 'J4 Wrist pitch', 'J5 Wrist roll'};

P.h  = 0.001;
P.Ts = 0.020;                                  % one 50 Hz servo frame

P.wnl  = [300; 280; 300; 330; 360];            % slew speed, deg/s
P.Esat = [12; 12; 12; 10; 10];                 % proportional band, deg
P.kps  = 1 ./ P.Esat;
P.taum = [0.060; 0.070; 0.050; 0.030; 0.020];  % s
P.db   = 0.25;                                 % servo deadband, deg
P.L    = 0.030;                                % USB + card + PWM delay, s

P.qu    = 0.1;                                 % command resolution, deg
P.qy    = 0.2;                                 % angle resolution, deg
P.sig_n = 0.15;                                % sensor noise std, deg

P.umin = [-90; -80; -90; -90; -90];
P.umax = [ 90;  80;  90;  90;  90];
P.R    = [120;  90; 120; 150; 180];            % command rate limit, deg/s

% gravity and 100 g payload, as fractions of stall torque on sin(phi2..phi4)
P.Gf = [0.00 0.00 0.00
        0.10 0.08 0.05
        0.00 0.08 0.05
        0.00 0.00 0.06
        0.00 0.00 0.00];
P.Gp = [0.000 0.000 0.000
        0.067 0.060 0.040
        0.000 0.060 0.040
        0.000 0.000 0.080
        0.000 0.000 0.000];

% absolute link angles phi = S*theta
P.S = [0 1 0 0 0
       0 1 1 0 0
       0 1 1 1 0];

% velocity coupling between joints
P.Kc = [0.00  0.00  0.00 0.00 0.00
        0.00  0.00 -0.06 0.00 0.00
        0.00 -0.12  0.00 0.00 0.00
        0.00  0.00 -0.08 0.00 0.05
        0.00  0.00  0.00 0.05 0.00];

P.link = [0.10; 0.20; 0.18; 0.12];             % d1 a2 a3 a4, m
end
