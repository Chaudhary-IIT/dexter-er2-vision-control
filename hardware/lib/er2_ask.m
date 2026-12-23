function v = er2_ask(prompt, default)
% Ask for a number. Enter keeps the default; without one it asks again.
while true
    if nargin < 2
        v = str2double(input([prompt ': '], 's'));
        if ~isnan(v), return; end
    else
        s = input(sprintf('%s [%g]: ', prompt, default), 's');
        if isempty(s), v = default; else, v = str2double(s); end
        return
    end
end
end
