function t = tic()
% Virtual clock for the tests: time only moves inside toc and pause, so the
% real-time scripts run as fast as they can and give the same result every time.
global CLOCK
if isempty(CLOCK), CLOCK = 0; end
t = CLOCK;
end
