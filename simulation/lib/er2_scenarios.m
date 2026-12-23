function sc = er2_scenarios(P, name, i)
% Validation scenarios.
%   S1  joint i alone, load step at 5 s
%   S2  all joints together, load step at 5 s
%   S3  pick-and-place cycle with a 100 g payload
%   S4  raw step references (provokes saturation and wind-up)
target = [60; 40; -50; 45; 75];
load_frac = [-0.15; -0.20; -0.15; -0.10; -0.10];     % of stall torque

sc.name = name;
sc.steps = struct('ton', {}, 'toff', {}, 'frac', {});
sc.payload = zeros(0, 2);
sc.tdist = NaN;

switch name
    case {'S1', 'S2'}
        dq = target; frac = load_frac; sc.seed = 3000;
        if strcmp(name, 'S1')
            on = (1:5)' == i;
            dq = dq .* on; frac = frac .* on;
            sc.seed = 2000 + (i - 1);
            sc.name = sprintf('S1_J%d', i);
        end
        T = er2_quintic_T(dq, P.R, 0.6);
        sc.kind = 'p2p'; sc.Tend = 8.0; sc.tdist = 5.0;
        sc.tmove = [0.5, 0.5 + T];
        sc.kt = [0, sc.tmove, sc.Tend];
        sc.kq = [zeros(2, 5); dq'; dq'];
        sc.steps = struct('ton', sc.tdist, 'toff', 1e9, 'frac', frac);

    case 'S3'
        Q = [  0  0  0  0  0
             -40 30 35 45  0
             -40 45 30 40  0
             -40 45 30 40  0
             -40 30 35 45  0
              50 30 35 45 60
              50 45 30 40 60
              50 45 30 40 60
               0  0  0  0  0];
        kt = [0, 0.5];
        for s = 2:size(Q, 1)
            dq = (Q(s, :) - Q(s - 1, :))';
            if any(dq), T = er2_quintic_T(dq, P.R, 0.6); else, T = 0.5; end
            kt(end + 1) = kt(end) + T;
        end
        sc.tgrasp = kt(4); sc.tdrop = kt(9);
        sc.kind = 'traj'; sc.Tend = ceil(kt(end) + 1.5); sc.seed = 4000;
        sc.tmove = [0.5, kt(end)];
        sc.kt = [kt, sc.Tend];
        sc.kq = [Q(1, :); Q; Q(end, :)];
        sc.payload = [sc.tgrasp, sc.tdrop];

    case 'S4'
        dq = [40; 30; -30; 40; 50];
        sc.kind = 'step'; sc.Tend = 4.0; sc.seed = 5000;
        sc.tmove = [0.5, 0.5];
        sc.kt = [0, 0.5, 0.5, sc.Tend];
        sc.kq = [zeros(2, 5); dq'; dq'];
end
end
