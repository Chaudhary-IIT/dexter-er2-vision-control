function t = toc(t0)
global CLOCK
CLOCK = CLOCK + 0.0005;
t = CLOCK - t0;
end
