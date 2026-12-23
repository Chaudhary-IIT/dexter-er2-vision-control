function H = er2_hw_open(~)
% Mock of drivers/er2_hw_open.
er2_mock_arm('reset');
H = struct('port', 'MOCK');
end
