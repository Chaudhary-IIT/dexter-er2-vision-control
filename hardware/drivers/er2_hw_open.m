function H = er2_hw_open(port)
% Connect to the Dexter ER2 through the vendor GUI's own .NET code.
%
% The servo card ignores frames written straight to the COM port, so the GUI
% assembly is loaded into MATLAB, its Connect button is pressed from code and
% er2_hw_send moves its sliders. The GUI timer does the actual transmission.
% Close any other GUI window first: only one program can own the port.
persistent last
GUIDIR = 'C:\Program Files (x86)\Default Company Name\Servo Motion Profile Generator Arm Setup';

if nargin < 1, port = ''; end
port = er2_hw_port(port);

dll = dir(fullfile(GUIDIR, '*.dll'));
for i = 1:numel(dll)
    try, NET.addAssembly(fullfile(GUIDIR, dll(i).name)); catch, end
end
app = dir(fullfile(GUIDIR, 'HEXAPOD*.exe'));
if isempty(app), error('No HEXAPOD*.exe in %s', GUIDIR); end
NET.addAssembly(fullfile(GUIDIR, app(1).name));

% a run that crashed can leave its GUI connected
if ~isempty(last)
    try
        if last.comport.IsOpen, last.press('btnOpenPort_Click'); end
        last.form.Close();
    catch
    end
    last = [];
end

form = HEXAPOD_GUI.Form1();
form.Show();
type = form.GetType();
flags = bitor(System.Reflection.BindingFlags.NonPublic, System.Reflection.BindingFlags.Instance);
flags = bitor(flags, System.Reflection.BindingFlags.Public);
get_field = @(name) type.GetField(name, flags).GetValue(form);
args = NET.createArray('System.Object', 2);
args(2) = System.EventArgs.Empty;
press = @(name) type.GetMethod(name, flags).Invoke(form, args);

list = get_field('cmbPortName');
k = -1;
for i = 0:list.Items.Count - 1
    if strcmpi(char(list.Items.Item(i).ToString()), port), k = i; end
end
if k < 0, list.Items.Add(port); k = list.Items.Count - 1; end
list.SelectedIndex = k;

comport = get_field('comport');
press('btnOpenPort_Click');
pause(1);
if ~comport.IsOpen
    % the port may still be held by a dead object from an earlier run
    System.GC.Collect(); System.GC.WaitForPendingFinalizers(); System.GC.Collect(); pause(1);
    press('btnOpenPort_Click'); pause(1);
end
if ~comport.IsOpen
    form.Close();
    error(['Could not open %s (ports on this PC: %s). Close every GUI window, restart MATLAB ' ...
           'and check Device Manager > Ports.'], port, strjoin(cellstr(serialportlist("all")), ', '));
end

% send only the six channels in use (26 instead of 82 bytes), every 50 ms
unused = [strcat('chb2', {'A','B','C','D','E','F'}), strcat('chb3', {'A','B','C','D','E','F'}), {'chbTilt', 'chbPan'}];
for i = 1:numel(unused), box = get_field(unused{i}); box.Checked = false; end
timer = get_field('thrdTimer');
if ~isempty(timer), timer.Change(int32(0), int32(50)); end

H = struct('port', port, 'form', form, 'comport', comport, 'press', press);
for c = 1:6
    name = ['macTB1' char('A' + c - 1) 'Servo'];
    H.angle{c} = get_field(name);
    H.speed{c} = get_field([name 'Velocity']);
end
last = H;

pause(1);
er2_hw_send([]);
fprintf('Arm connected on %s\n', port);
end
