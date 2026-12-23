% Runs every simulation study and writes the tables and figures to
% simulation/output. Works in MATLAB (R2019b+) and GNU Octave; the Simulink
% comparison is skipped when Simulink is not installed.
clear; clc; close all;
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, 'lib'), fullfile(here, 'studies'), fullfile(here, 'simulink'));

out.tables  = fullfile(here, 'output', 'tables');
out.figures = fullfile(here, 'output', 'figures');
out.plots   = ~er2_is_octave();
if ~exist(out.tables, 'dir'),  mkdir(out.tables);  end
if ~exist(out.figures, 'dir'), mkdir(out.figures); end

P = er2_params();
D = er2_design_settings();
tic;

id = study_identification(P, out);
study_interaction(P, out);
ctrl = study_design(P, D, id, out);
study_tracking(P, ctrl, out);
study_ablation(P, D, ctrl, out);
study_noise(P, ctrl, out);
study_robustness(P, ctrl, out);
study_sampling(P, ctrl, out);
study_simulink(P, ctrl, out);

fprintf('\n%-15s %6s %6s %8s %6s\n', 'joint', 'Kp', 'Ki', 'Kd', 'Tt');
C = ctrl.final;
for i = 1:5
    fprintf('%-15s %6.2f %6.2f %8.4f %6.3f\n', P.names{i}, C.Kp(i), C.Ki(i), C.Kd(i), C.Tt(i));
end
fprintf('done in %.0f s, tables in %s\n', toc, out.tables);
