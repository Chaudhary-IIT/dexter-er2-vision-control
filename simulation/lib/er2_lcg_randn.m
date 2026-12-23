function z = er2_lcg_randn(seed, n)
% Gaussian noise from an LCG and Box-Muller. Same sequence in MATLAB, Simulink
% and Python for the same seed.
s = mod(seed, 4294967296);
z = zeros(n, 1);
i = 1;
while i <= n
    s = mod(1664525 * s + 1013904223, 4294967296);
    u1 = (s + 1) / 4294967297;
    s = mod(1664525 * s + 1013904223, 4294967296);
    u2 = (s + 1) / 4294967297;
    rr = sqrt(-2 * log(u1));
    z(i) = rr * cos(2 * pi * u2);
    if i + 1 <= n
        z(i + 1) = rr * sin(2 * pi * u2);
    end
    i = i + 2;
end
end
