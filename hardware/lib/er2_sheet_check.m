function ok = er2_sheet_check(cal, heights)
% Check that all five targets are reachable at the given heights (mm). If not,
% print the sheet positions R0 that would work.
ok = reachable(cal, heights, 0);
if ok, return; end
R = 40:5:400; good = false(size(R));
for i = 1:numel(R)
    c = cal; c.R0 = R(i);
    good(i) = reachable(c, heights, 10);
end
if any(good)
    fprintf(2, 'Targets out of reach with the sheet at R0 = %.0f mm. Move its top edge to %d..%d mm from the base axis.\n', ...
            cal.R0, R(find(good, 1)), R(find(good, 1, 'last')));
else
    fprintf(2, 'No sheet position reaches all five targets. Check L1, L2, L3 and H.\n');
end
end

function ok = reachable(cal, heights, margin)
T = er2_targets(cal);
for i = 1:numel(T)
    for z = heights
        for dx = unique([-margin 0 margin])
            [~, ~, ~, ok] = er2_hw_ik([T(i).xy + [dx 0], z], cal);
            if ~ok, return; end
        end
    end
end
end
