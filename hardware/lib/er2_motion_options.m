function o = er2_motion_options()
% Tuning of the camera loop in er2_hw_move and er2_goto.
o.FEEDBACK = true;
o.SLEW    = 30;      % command rate limit, units/s
o.DZ      = 0.5;     % no integration below this error, deg
o.DZP     = 1.0;     % no proportional action below this error, deg
o.KPS     = 1.0;     % scale on Kp
o.FREEZE  = 0.5;     % no integration while moving and this long after, s
o.LATCH   = 1.5;     % freeze the command at the latest this long after a move, s
o.BAND    = 1.5;     % ... or once all joints are this close, deg
o.YJUMP   = 25;      % reject a joint reading that jumps more than this, deg
o.PHIMAX  = 35;      % camera usable up to this base angle, deg
o.BASEPRE = 8;       % base overshoot before the final approach, units
o.BASET   = 2.0;     % duration of that approach, s
end
