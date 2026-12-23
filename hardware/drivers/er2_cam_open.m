function cam = er2_cam_open(idx)
% Open the webcam at 640x480. Returns cam.grab() and cam.close().
% Uses the USB webcam support package, or the winvideo adaptor as a fallback.
if nargin < 1, idx = 1; end
try
    w = webcam(idx);
    try, w.Resolution = '640x480'; catch, end
    cam.name = 'webcam';
    cam.grab = @() snapshot(w);
    cam.close = @() delete(w);
catch e1
    try
        info = imaqhwinfo('winvideo');
        k = min(idx, numel(info.DeviceIDs));
        fmt = info.DeviceInfo(k).SupportedFormats;
        vga = fmt(contains(fmt, '640x480'));
        if isempty(vga), vga = fmt; end
        v = videoinput('winvideo', info.DeviceIDs{k}, vga{1});
        v.ReturnedColorSpace = 'rgb';
        v.FramesPerTrigger = 1; v.TriggerRepeat = Inf;
        triggerconfig(v, 'manual');
        start(v);
        cam.name = 'winvideo';
        cam.grab = @() getsnapshot(v);
        cam.close = @() delete(v);
    catch e2
        error('No webcam available.\n  webcam: %s\n  winvideo: %s', e1.message, e2.message);
    end
end
for k = 1:5, cam.grab(); end        % let the exposure settle
end
