function port = er2_hw_port(port)
% Return a valid COM port. If the given one does not exist, take the only port
% that is not COM1, or ask.
all_ports = cellstr(serialportlist("all"));
if ~isempty(port) && any(strcmpi(all_ports, port)), return; end
cand = all_ports(~strcmpi(all_ports, 'COM1'));
if isscalar(cand)
    port = cand{1};
    return
end
fprintf('Ports on this PC: %s\n', strjoin(all_ports, ', '));
port = input('Arm port: ', 's');
end
