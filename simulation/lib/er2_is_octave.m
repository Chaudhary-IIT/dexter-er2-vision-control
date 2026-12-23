function tf = er2_is_octave()
tf = exist('OCTAVE_VERSION', 'builtin') ~= 0;
end
