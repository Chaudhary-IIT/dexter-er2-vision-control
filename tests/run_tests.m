% Test run for MATLAB or Octave:  cd tests; run_tests
% No hardware needed, the arm and the camera are simulated.
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(fullfile(root, 'simulation', 'lib'), fullfile(root, 'simulation', 'studies'), ...
        fullfile(root, 'hardware', 'lib'), fullfile(root, 'hardware', 'mock'));
if er2_is_octave()
    pkg load image
    warning('off', 'Octave:shadowed-function');
end

names = {'test_design', 'test_tracking', 'test_kinematics', 'test_marker_tracking', 'test_camera_loop'};
failed = 0;
for k = 1:numel(names)
    try
        feval(names{k});
        fprintf('ok      %s\n', names{k});
    catch e
        failed = failed + 1;
        fprintf('FAILED  %s: %s\n', names{k}, e.message);
    end
end
if failed, error('%d of %d tests failed', failed, numel(names)); end
fprintf('all %d tests passed\n', numel(names));
