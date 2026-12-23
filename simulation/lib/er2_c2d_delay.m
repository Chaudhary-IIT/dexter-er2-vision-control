function [num, den] = er2_c2d_delay(model, Ts)
% Exact ZOH discretisation with a fractional input delay L = d*Ts + dl:
%   x[k+1] = Phi x[k] + Gb u[k-d] + Ga u[k-d-1]
% Returns descending powers of z. Matches c2d(...,'zoh') without the toolbox.
switch model.type
    case 'SOPDT'
        wn = model.wn; z = model.zeta; K = model.K;
        A = [0 1; -wn * wn, -2 * z * wn];
        B = [0; K * wn * wn];
        Cm = [1 0];
    otherwise
        A = -1 / model.tau;
        B = model.K / model.tau;
        Cm = 1;
end
n = size(A, 1);
L = model.L;
d = floor(L / Ts);
dl = L - d * Ts;
[Phi, ~] = zoh(A, B, n, Ts);
[E1, G1] = zoh(A, B, n, Ts - dl);
[~, G2] = zoh(A, B, n, dl);
Gb = G1;
Ga = E1 * G2;
pPhi = real(poly(Phi));
nb = real(poly(Phi - Gb * Cm)) - pPhi;
na = real(poly(Phi - Ga * Cm)) - pPhi;
num = [nb, 0] + [0, na];
den = conv(pPhi, [1, zeros(1, d + 1)]);
end

function [E, G] = zoh(A, B, n, tau)
Mx = zeros(n + 1);
Mx(1:n, 1:n) = A * tau;
Mx(1:n, n + 1) = B * tau;
Ex = expm(Mx);
E = Ex(1:n, 1:n);
G = Ex(1:n, n + 1);
end
