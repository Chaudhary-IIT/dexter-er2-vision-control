function en = er2_ee_error(P, out)
% Tool-tip position error |FK(theta) - FK(r)| in mm.
pe = er2_fk(P, out.theta) - er2_fk(P, out.r);
en = sqrt(sum(pe .^ 2, 2)) * 1000;
end
