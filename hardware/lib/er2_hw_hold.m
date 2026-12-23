function er2_hw_hold(H, T)
% Wait T seconds while repeating the current command.
t0 = tic;
while toc(t0) < T
    er2_hw_send(H);
    pause(0.2);
end
end
