function p = er2_fk(P, q)
% Tool-tip position (m) for q in deg (n x 5). All zero = arm pointing up.
d1 = P.link(1); a2 = P.link(2); a3 = P.link(3); a4 = P.link(4);
d2r = pi / 180;
p2 = q(:, 2) * d2r;
p3 = (q(:, 2) + q(:, 3)) * d2r;
p4 = (q(:, 2) + q(:, 3) + q(:, 4)) * d2r;
rr = a2 * sin(p2) + a3 * sin(p3) + a4 * sin(p4);
z = d1 + a2 * cos(p2) + a3 * cos(p3) + a4 * cos(p4);
x = rr .* cos(q(:, 1) * d2r);
y = rr .* sin(q(:, 1) * d2r);
p = [x, y, z];
end
