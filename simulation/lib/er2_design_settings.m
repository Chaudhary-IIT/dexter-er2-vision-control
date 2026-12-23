function D = er2_design_settings()
% Design specs and search grids, shared by all five joints.
D.MS_MAX = 1.4;
D.PM_MIN = 55;
D.MS_ROB = 2.0;
D.NOISE_BUDGET = 0.05;        % deg, half the command resolution

D.KD_GRID = (0:6) * 0.0025;
D.KP_GRID = (0:40) * 0.02;
D.KI_GRID = 0.2 + (0:148) * 0.1;

% factors on [wn zeta delay gain]
D.ROB_SET = [0.7 1.0 1.0  1.0
             1.0 0.7 1.0  1.0
             1.0 1.0 2.0  1.0
             1.0 1.0 1.0  1.2
             0.8 0.8 1.67 1.1];
end
