function mdl = er2_build_simulink(P, C, mdl)
% Build the five-joint loop as a Simulink model from native blocks only, so it is
% independent of er2_simulate. Saved as <mdl>.slx in this folder.
%
%   references -> Ctrl_J1..J5 (Ts) -> quantiser -> transport delay -> ER2_Plant
%   ER2_Plant -> sampler -> + noise -> ADC quantiser -> controllers
%   fixed-step ode4 at P.h
if nargin < 3 || isempty(mdl), mdl = 'ER2_FiveJoint'; end
here = fileparts(mfilename('fullpath'));
fslx = fullfile(here, [mdl '.slx']);
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist(fslx, 'file'), delete(fslx); end
new_system(mdl);
load_system(mdl);

Ts = C.Ts; h = P.h; nL = round(P.L / h);
sTs = num(Ts);
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', num(h), ...
    'StopTime', '8', 'SolverMode', 'SingleTasking', 'ReturnWorkspaceOutputs', 'on');

% sources
fw = {'Ref_r', 'ER2_R', Ts; 'Ref_ra', 'ER2_RA', Ts; 'Ref_rda', 'ER2_RDA', Ts; ...
      'Ref_rdda', 'ER2_RDDA', Ts; 'Noise', 'ER2_N', Ts; 'Load', 'ER2_D', h};
for n = 1:size(fw, 1)
    yy = 40 + (n - 1) * 90;
    if n >= 5, yy = yy + 280; end
    add_block('simulink/Sources/From Workspace', [mdl '/' fw{n, 1}], ...
        'Position', [20 yy 110 yy + 30], 'VariableName', fw{n, 2}, 'SampleTime', num(fw{n, 3}), ...
        'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value');
end
dm = {'DemR', 'Ref_r'; 'DemRA', 'Ref_ra'; 'DemRDA', 'Ref_rda'; 'DemRDDA', 'Ref_rdda'};
for n = 1:4
    yy = 20 + (n - 1) * 90;
    add_block('simulink/Signal Routing/Demux', [mdl '/' dm{n, 1}], 'Outputs', '5', ...
        'Position', [170 yy 175 yy + 70]);
    add_line(mdl, [dm{n, 2} '/1'], [dm{n, 1} '/1'], 'autorouting', 'on');
end

% controllers
for i = 1:5
    yy = 20 + (i - 1) * 130;
    build_ctrl(mdl, i, C, [380 yy 520 yy + 100]);
end

% command path, plant, measurement
add_block('simulink/Signal Routing/Mux', [mdl '/Vmux'], 'Inputs', '5', 'Position', [600 40 605 640]);
add_block('simulink/Discontinuities/Quantizer', [mdl '/CmdQuant'], 'QuantizationInterval', num(P.qu), ...
    'Position', [650 325 700 355]);
add_block('simulink/Discrete/Delay', [mdl '/CommDelay'], 'DelayLength', sprintf('%d', nL), ...
    'SampleTime', num(h), 'InitialCondition', '0', 'Position', [740 320 790 360]);
build_plant(mdl, P, [840 310 960 400]);
add_block('simulink/Discrete/Zero-Order Hold', [mdl '/Sampler'], 'SampleTime', sTs, ...
    'Position', [1010 335 1050 365]);
add_block('simulink/Math Operations/Sum', [mdl '/NoiseSum'], 'Inputs', '++', ...
    'Position', [1090 335 1110 375]);
add_block('simulink/Discontinuities/Quantizer', [mdl '/ADC'], 'QuantizationInterval', num(P.qy), ...
    'Position', [1150 340 1200 370]);
add_block('simulink/Signal Routing/Demux', [mdl '/YDem'], 'Outputs', '5', 'Position', [1250 300 1255 420]);
add_block('simulink/Sinks/To Workspace', [mdl '/LogTheta'], 'VariableName', 'sl_theta', ...
    'SaveFormat', 'Array', 'MaxDataPoints', 'inf', 'SampleTime', sTs, 'Position', [1100 440 1180 470]);
add_block('simulink/Sinks/To Workspace', [mdl '/LogV'], 'VariableName', 'sl_v', ...
    'SaveFormat', 'Array', 'MaxDataPoints', 'inf', 'SampleTime', sTs, 'Position', [650 420 730 450]);
add_block('simulink/Sinks/To Workspace', [mdl '/LogY'], 'VariableName', 'sl_y', ...
    'SaveFormat', 'Array', 'MaxDataPoints', 'inf', 'SampleTime', sTs, 'Position', [1250 460 1330 490]);

for i = 1:5
    c = sprintf('Ctrl_J%d', i);
    add_line(mdl, sprintf('DemR/%d', i), [c '/1'], 'autorouting', 'on');
    add_line(mdl, sprintf('DemRA/%d', i), [c '/2'], 'autorouting', 'on');
    add_line(mdl, sprintf('DemRDA/%d', i), [c '/3'], 'autorouting', 'on');
    add_line(mdl, sprintf('DemRDDA/%d', i), [c '/4'], 'autorouting', 'on');
    add_line(mdl, sprintf('YDem/%d', i), [c '/5'], 'autorouting', 'on');
    add_line(mdl, [c '/1'], sprintf('Vmux/%d', i), 'autorouting', 'on');
end
add_line(mdl, 'Vmux/1', 'CmdQuant/1', 'autorouting', 'on');
add_line(mdl, 'Vmux/1', 'LogV/1', 'autorouting', 'on');
add_line(mdl, 'CmdQuant/1', 'CommDelay/1', 'autorouting', 'on');
add_line(mdl, 'CommDelay/1', 'ER2_Plant/1', 'autorouting', 'on');
add_line(mdl, 'Load/1', 'ER2_Plant/2', 'autorouting', 'on');
add_line(mdl, 'ER2_Plant/1', 'Sampler/1', 'autorouting', 'on');
add_line(mdl, 'Sampler/1', 'NoiseSum/1', 'autorouting', 'on');
add_line(mdl, 'Sampler/1', 'LogTheta/1', 'autorouting', 'on');
add_line(mdl, 'Noise/1', 'NoiseSum/2', 'autorouting', 'on');
add_line(mdl, 'NoiseSum/1', 'ADC/1', 'autorouting', 'on');
add_line(mdl, 'ADC/1', 'YDem/1', 'autorouting', 'on');
add_line(mdl, 'ADC/1', 'LogY/1', 'autorouting', 'on');

save_system(mdl, fslx);
end

function build_ctrl(mdl, i, C, pos)
Ts = C.Ts; sTs = num(Ts);
sub = sprintf('%s/Ctrl_J%d', mdl, i);
add_block('simulink/Ports & Subsystems/Subsystem', sub, 'Position', pos);
clear_subsystem(sub);
a = C.Tf(i) / (C.Tf(i) + Ts);
if isinf(C.Tt(i)), invTt = 0; else, invTt = 1 / C.Tt(i); end
inn = {'r', 'ra', 'rda', 'rdda', 'y'};
for p = 1:5
    add_block('simulink/Sources/In1', [sub '/' inn{p}], 'Port', sprintf('%d', p), ...
        'Position', [20 30 + (p - 1) * 70 50 44 + (p - 1) * 70]);
end
B = {
    'Err',    'simulink/Math Operations/Sum', {'Inputs', '+-'}, [110 30 130 70]
    'Filt',   'simulink/Discrete/Discrete Transfer Fcn', {'Numerator', sprintf('[%s 0]', num(1 - a)), ...
              'Denominator', sprintf('[1 %s]', num(-a)), 'SampleTime', sTs}, [170 30 250 70]
    'Kp',     'simulink/Math Operations/Gain', {'Gain', num(C.Kp(i))}, [300 30 340 60]
    'EfPrev', 'simulink/Discrete/Unit Delay', {'SampleTime', sTs}, [300 90 340 120]
    'dEf',    'simulink/Math Operations/Sum', {'Inputs', '+-'}, [380 80 400 120]
    'KdTs',   'simulink/Math Operations/Gain', {'Gain', num(C.Kd(i) / Ts)}, [430 85 480 115]
    'Ki',     'simulink/Math Operations/Gain', {'Gain', num(C.Ki(i))}, [300 150 340 180]
    'Iin',    'simulink/Math Operations/Sum', {'Inputs', '++'}, [380 150 400 190]
    'ITs',    'simulink/Math Operations/Gain', {'Gain', sTs}, [430 155 470 185]
    'Inext',  'simulink/Math Operations/Sum', {'Inputs', '++'}, [500 150 520 190]
    'Istate', 'simulink/Discrete/Unit Delay', {'SampleTime', sTs}, [560 155 600 185]
    'FFv',    'simulink/Math Operations/Gain', {'Gain', num(C.c1(i))}, [110 230 160 260]
    'FFa',    'simulink/Math Operations/Gain', {'Gain', num(C.c2(i))}, [110 300 160 330]
    'FFsum',  'simulink/Math Operations/Sum', {'Inputs', '+++'}, [200 220 220 300]
    'FFk',    'simulink/Math Operations/Gain', {'Gain', num(C.useFF / C.Khat(i))}, [250 245 300 275]
    'Usum',   'simulink/Math Operations/Sum', {'Inputs', '++++'}, [650 40 670 160]
    'Vprev',  'simulink/Discrete/Unit Delay', {'SampleTime', sTs}, [700 220 740 250]
    'dU',     'simulink/Math Operations/Sum', {'Inputs', '+-'}, [710 90 730 130]
    'Slew',   'simulink/Discontinuities/Saturation', {'UpperLimit', num(C.R(i) * Ts), ...
              'LowerLimit', num(-C.R(i) * Ts)}, [760 95 800 125]
    'Wsum',   'simulink/Math Operations/Sum', {'Inputs', '++'}, [830 90 850 130]
    'Range',  'simulink/Discontinuities/Saturation', {'UpperLimit', num(C.umax(i)), ...
              'LowerLimit', num(C.umin(i))}, [880 95 920 125]
    'AWerr',  'simulink/Math Operations/Sum', {'Inputs', '+-'}, [700 280 720 320]
    'AWgain', 'simulink/Math Operations/Gain', {'Gain', num(invTt)}, [740 285 790 315]};
for n = 1:size(B, 1)
    add_block(B{n, 2}, [sub '/' B{n, 1}], B{n, 3}{:}, 'Position', B{n, 4});
end
add_block('simulink/Sinks/Out1', [sub '/v'], 'Port', '1', 'Position', [970 100 1000 114]);
L = {'r/1', 'Err/1'; 'y/1', 'Err/2'; 'Err/1', 'Filt/1'; ...
     'Filt/1', 'Kp/1'; 'Filt/1', 'EfPrev/1'; 'Filt/1', 'dEf/1'; 'EfPrev/1', 'dEf/2'; ...
     'dEf/1', 'KdTs/1'; 'Filt/1', 'Ki/1'; ...
     'ra/1', 'FFsum/1'; 'rda/1', 'FFv/1'; 'FFv/1', 'FFsum/2'; 'rdda/1', 'FFa/1'; 'FFa/1', 'FFsum/3'; ...
     'FFsum/1', 'FFk/1'; ...
     'FFk/1', 'Usum/1'; 'Kp/1', 'Usum/2'; 'Istate/1', 'Usum/3'; 'KdTs/1', 'Usum/4'; ...
     'Usum/1', 'dU/1'; 'Vprev/1', 'dU/2'; 'dU/1', 'Slew/1'; 'Slew/1', 'Wsum/1'; 'Vprev/1', 'Wsum/2'; ...
     'Wsum/1', 'Range/1'; 'Range/1', 'v/1'; 'Range/1', 'Vprev/1'; ...
     'Range/1', 'AWerr/1'; 'Usum/1', 'AWerr/2'; 'AWerr/1', 'AWgain/1'; ...
     'Ki/1', 'Iin/1'; 'AWgain/1', 'Iin/2'; 'Iin/1', 'ITs/1'; 'ITs/1', 'Inext/1'; ...
     'Istate/1', 'Inext/2'; 'Inext/1', 'Istate/1'};
for n = 1:size(L, 1)
    add_line(sub, L{n, 1}, L{n, 2}, 'autorouting', 'on');
end
end

function build_plant(mdl, P, pos)
sub = [mdl '/ER2_Plant'];
add_block('simulink/Ports & Subsystems/Subsystem', sub, 'Position', pos);
clear_subsystem(sub);
add_block('simulink/Sources/In1', [sub '/ud'], 'Port', '1', 'Position', [20 40 50 54]);
add_block('simulink/Sources/In1', [sub '/d'], 'Port', '2', 'Position', [20 260 50 274]);
Gg = diag(P.wnl) * P.Gf;
B = {
    'Es',     'simulink/Math Operations/Sum', {'Inputs', '+-'}, [90 30 110 70]
    'DZ',     'simulink/Discontinuities/Dead Zone', {'LowerValue', num(-P.db), 'UpperValue', num(P.db)}, [140 35 190 65]
    'Kps',    'simulink/Math Operations/Gain', {'Gain', vec(P.kps), 'Multiplication', 'Element-wise(K.*u)'}, [220 35 270 65]
    'Duty',   'simulink/Discontinuities/Saturation', {'UpperLimit', '1', 'LowerLimit', '-1'}, [300 35 340 65]
    'Wnl',    'simulink/Math Operations/Gain', {'Gain', vec(P.wnl), 'Multiplication', 'Element-wise(K.*u)'}, [370 35 420 65]
    'Phi',    'simulink/Math Operations/Gain', {'Gain', mat2str(P.S, 17), 'Multiplication', 'Matrix(K*u)'}, [220 130 270 160]
    'D2R',    'simulink/Math Operations/Gain', {'Gain', num(pi / 180)}, [300 130 340 160]
    'Sin',    'simulink/Math Operations/Trigonometric Function', {'Operator', 'sin'}, [370 130 410 160]
    'Grav',   'simulink/Math Operations/Gain', {'Gain', mat2str(Gg, 17), 'Multiplication', 'Matrix(K*u)'}, [440 130 490 160]
    'Coup',   'simulink/Math Operations/Gain', {'Gain', mat2str(P.Kc, 17), 'Multiplication', 'Matrix(K*u)'}, [440 190 490 220]
    'Acc',    'simulink/Math Operations/Sum', {'Inputs', '+-+++'}, [540 30 560 270]
    'InvTau', 'simulink/Math Operations/Gain', {'Gain', vec(1 ./ P.taum), 'Multiplication', 'Element-wise(K.*u)'}, [590 135 640 165]
    'IntW',   'simulink/Continuous/Integrator', {'InitialCondition', '0'}, [670 135 700 165]
    'IntTh',  'simulink/Continuous/Integrator', {'InitialCondition', '0'}, [740 135 770 165]};
for n = 1:size(B, 1)
    add_block(B{n, 2}, [sub '/' B{n, 1}], B{n, 3}{:}, 'Position', B{n, 4});
end
add_block('simulink/Sinks/Out1', [sub '/theta'], 'Port', '1', 'Position', [820 143 850 157]);
L = {'ud/1', 'Es/1'; 'IntTh/1', 'Es/2'; 'Es/1', 'DZ/1'; 'DZ/1', 'Kps/1'; 'Kps/1', 'Duty/1'; ...
     'Duty/1', 'Wnl/1'; 'Wnl/1', 'Acc/1'; 'IntW/1', 'Acc/2'; ...
     'IntTh/1', 'Phi/1'; 'Phi/1', 'D2R/1'; 'D2R/1', 'Sin/1'; 'Sin/1', 'Grav/1'; 'Grav/1', 'Acc/3'; ...
     'IntW/1', 'Coup/1'; 'Coup/1', 'Acc/4'; 'd/1', 'Acc/5'; ...
     'Acc/1', 'InvTau/1'; 'InvTau/1', 'IntW/1'; 'IntW/1', 'IntTh/1'; 'IntTh/1', 'theta/1'};
for n = 1:size(L, 1)
    add_line(sub, L{n, 1}, L{n, 2}, 'autorouting', 'on');
end
end

function clear_subsystem(sub)
% drop the default In1 -> Out1 pair of a new Subsystem block
try
    Simulink.SubSystem.deleteContents(sub);
catch
    try, delete_line(sub, 'In1/1', 'Out1/1'); catch, end
    try, delete_block([sub '/In1']); catch, end
    try, delete_block([sub '/Out1']); catch, end
end
end

function s = num(x)
s = sprintf('%.17g', x);
end

function s = vec(x)
s = mat2str(x(:)', 17);
end
