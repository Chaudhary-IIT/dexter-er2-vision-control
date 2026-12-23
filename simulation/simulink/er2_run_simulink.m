function out = er2_run_simulink(mdl, P, C, sc, refs, dist, noise)
% Run the Simulink model on the given reference, load and noise sequences. The
% From Workspace blocks hold their value; time stamps sit half a sample early so
% that every hit picks the intended row.
Ts = C.Ts; h = P.h;
N = round(sc.Tend / Ts);
Nf = round(sc.Tend / h);
tk = [0; ((1:N)' - 0.5) * Ts];
tf = [0; ((1:Nf)' - 0.5) * h];
assignin('base', 'ER2_R', [tk, refs.R]);
assignin('base', 'ER2_RA', [tk, refs.RA]);
assignin('base', 'ER2_RDA', [tk, refs.RDA]);
assignin('base', 'ER2_RDDA', [tk, refs.RDDA]);
assignin('base', 'ER2_N', [tk, noise]);
assignin('base', 'ER2_D', [tf, dist]);
if ~bdIsLoaded(mdl), load_system(mdl); end
set_param(mdl, 'StopTime', sprintf('%.17g', sc.Tend));
so = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
out.theta = so.get('sl_theta');
out.v = so.get('sl_v');
out.y = so.get('sl_y');
n = min([size(out.theta, 1), size(out.v, 1), N + 1]);
out.theta = out.theta(1:n, :); out.v = out.v(1:n, :); out.y = out.y(1:n, :);
out.t = (0:n - 1)' * Ts;
out.r = refs.R(1:n, :);
end
