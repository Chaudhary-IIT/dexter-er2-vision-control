function er2_savefig(fig, fname)
% Save a figure as PNG, and as .fig when MATLAB supports it.
try
    exportgraphics(fig, fname, 'Resolution', 200);
catch
    set(fig, 'PaperPositionMode', 'auto');
    print(fig, fname, '-dpng', '-r200');
end
try
    savefig(fig, strrep(fname, '.png', '.fig'));
catch
end
end
