function v = er2_read_nudge(prompt)
% Read [out left up] in mm, missing entries are zero. Empty when done.
v = input(prompt);
if ~isempty(v), v = v(:)'; v(end + 1:3) = 0; end
end
