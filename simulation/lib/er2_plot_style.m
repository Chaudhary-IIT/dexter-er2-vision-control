function [col, grey] = er2_plot_style()
% Joint colours and default axes style for the report figures.
col = [42 120 214; 235 104 52; 27 175 122; 237 161 0; 232 123 164; 0 131 0; 98 80 214; 227 73 72] / 255;
grey = [0.54 0.54 0.52];
set(groot, 'defaultAxesFontSize', 9, 'defaultLineLineWidth', 1.4, 'defaultAxesColorOrder', col(1:5, :), ...
    'defaultAxesBox', 'off', 'defaultAxesXGrid', 'on', 'defaultAxesYGrid', 'on', 'defaultFigureColor', 'w');
end
