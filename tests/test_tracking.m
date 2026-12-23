function test_tracking()
% Simultaneous five-joint move with the published gains.
P = er2_params();
f = fopen(fullfile(fileparts(mfilename('fullpath')), '..', 'results', 'simulation', 'T1_identification.csv'));
c = textscan(f, '%s %s %f %f %f %f %f %f %f %f %f', 'Delimiter', ',', 'HeaderLines', 1);
fclose(f);
k = find(strcmp(c{2}, 'M2'));
for i = 1:5, models{i} = struct('L', c{4}(k(i)), 'wn', c{6}(k(i)), 'zeta', c{7}(k(i))); end
gains = [0.16 4.2 0.005; 0.12 3.7 0.0075; 0.20 4.4 0.005; 0.22 5.4 0.0025; 0.26 5.7 0];
sc = er2_scenarios(P, 'S2');
m = er2_metrics(P, sc, er2_simulate(P, er2_make_controller(P, 'final', gains, models), sc));
assert(all(abs([m.joint.rms_track] - [0.1416 0.2335 0.1531 0.1502 0.1108]) < 1e-3));
assert(all([m.joint.overshoot] < 0.5));
end
