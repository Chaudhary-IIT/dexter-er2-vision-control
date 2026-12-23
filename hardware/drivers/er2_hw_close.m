function er2_hw_close(H)
try
    H.press('btnOpenPort_Click');
    pause(0.5);
    H.form.Close();
catch
end
fprintf('Port %s closed\n', H.port);
end
