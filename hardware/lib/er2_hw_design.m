function D = er2_hw_design(mdl, Ts, showplot)
% PI design for one camera-measured joint from its FOPDT model.
%   C(z) = Kp + Ki*Ts/(z - 1), feedforward r/K
%   initial  integral only, Ki = 1 / (2K (L + tau + Ts/2))
%   final    largest Ki with Ms <= 1.4 and PM >= 55 deg, and Ms <= 2 when the
%            gain (x1.2), delay (x1.5) and time constant (x1.5) are off
if nargin < 3, showplot = false; end
w = logspace(-2, log10(pi / Ts) - 1e-6, 4000);
z = exp(1i * w * Ts);
G = plant(mdl, Ts, z);

factors = [1.2 1 1; 1 1.5 1; 1 1 1.5; 1.2 1.5 1.5];     % on K, L, tau
for i = 1:4
    m = mdl; f = factors(i, :);
    m.K = m.K * f(1); m.L = m.L * f(2); m.tau = m.tau * f(3);
    Gp{i} = plant(m, Ts, z);
end

best = [];
for Kp = 0:0.02:1
    for Ki = 0.1:0.1:30
        C = Kp + Ki * Ts ./ (z - 1);
        if peak(C .* G) > 1.4 || phase_margin(C .* G, w) < 55, break; end
        if any(cellfun(@(g) peak(C .* g), Gp) > 2), break; end
        if isempty(best) || Ki > best(2), best = [Kp, Ki]; end
    end
end
if isempty(best), error('No PI meets the constraints, check the model.'); end

D.Ts = Ts; D.mdl = mdl;
D.initial = analyse(0, 1 / (2 * mdl.K * (mdl.L + mdl.tau + Ts / 2)), Ts, w, G, mdl);
D.final = analyse(best(1), best(2), Ts, w, G, mdl);
for name = {'initial', 'final'}
    r = D.(name{1});
    fprintf('  %-8s Kp %.2f  Ki %.2f  Ms %.2f  PM %.1f deg  GM %.1f dB  delay margin %.0f ms\n', ...
            name{1}, r.Kp, r.Ki, r.Ms, r.PM, r.GM, 1e3 * r.DM);
end

if showplot
    figure('Name', 'Loop design');
    for name = {'initial', 'final'}
        r = D.(name{1}); L = (r.Kp + r.Ki * Ts ./ (z - 1)) .* G;
        subplot(2, 1, 1); semilogx(w, 20 * log10(abs(L))); hold on; grid on;
        subplot(2, 1, 2); semilogx(w, 20 * log10(abs(1 ./ (1 + L)))); hold on; grid on;
    end
    subplot(2, 1, 1); ylabel('|L| (dB)'); legend('initial', 'final');
    subplot(2, 1, 2); ylabel('|S| (dB)'); xlabel('\omega (rad/s)'); yline(20 * log10(1.4), 'k:');
end
end

function G = plant(m, Ts, z)
[b, a, d] = zoh(m, Ts);
G = polyval(b, z) ./ (z .^ (d + 1) .* polyval(a, z));
end

function [b, a, d] = zoh(m, Ts)
% exact ZOH with delay d*Ts + th
d = floor(m.L / Ts); th = m.L - d * Ts;
if m.tau > 1e-6
    p = exp(-Ts / m.tau); q = exp(-(Ts - th) / m.tau);
    b = m.K * [1 - q, q - p]; a = [1, -p];
else
    b = m.K * [1 - th / Ts, th / Ts]; a = 1;
end
end

function Ms = peak(L)
Ms = max(abs(1 ./ (1 + L)));
end

function [pm, wc] = phase_margin(L, w)
i = find(abs(L) >= 1, 1, 'last');
if isempty(i) || i == numel(w), pm = 180; wc = NaN; return; end
pm = mod(angle(L(i)) * 180 / pi + 360, 360) - 180;
wc = w(i);
end

function r = analyse(Kp, Ki, Ts, w, G, mdl)
z = exp(1i * w * Ts);
L = (Kp + Ki * Ts ./ (z - 1)) .* G;
r.Kp = Kp; r.Ki = Ki;
r.Ms = peak(L);
[r.PM, r.wc] = phase_margin(L, w);
r.DM = r.PM * pi / 180 / r.wc;
k = find(unwrap(angle(L)) < -pi, 1);
if isempty(k), r.GM = Inf; else, r.GM = -20 * log10(abs(L(k))); end

[b, a, d] = zoh(mdl, Ts);
den = conv([1 -1], [a, zeros(1, d + 1)]);
num = conv([Kp, Ki * Ts - Kp], b);
den(end - numel(num) + 1:end) = den(end - numel(num) + 1:end) + num;
r.poles = roots(den);
end
