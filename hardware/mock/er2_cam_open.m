function cam = er2_cam_open(~)
% Mock of drivers/er2_cam_open: renders the markers of the simulated arm.
cam = struct('name', 'mock', 'grab', @() er2_mock_arm('grab'), 'close', @() []);
end
