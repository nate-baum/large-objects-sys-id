%% Quick MATLAB check plot for the exported wheelbarrow results.
clear; clc; close all;

script_dir = fileparts(mfilename('fullpath'));
csv_file = fullfile(script_dir, '..', 'tikz', 'data', 'wheelbarrow_results.csv');
T = readtable(csv_file);

figure('Color', 'w', 'Name', 'Wheelbarrow Results Check');
tl = tiledlayout(5, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile;
plot(T.t, T.x, 'Color', [0.90 0.55 0.00]); hold on;
plot(T.t, T.y, 'Color', [0.00 0.62 0.45]);
ylabel('Pos. (m)'); grid on; legend('x_c', 'y_c', 'Location', 'best');

nexttile;
plot(T.t, T.theta, 'Color', [0.34 0.71 0.89]); hold on;
plot(T.t, T.phi, 'Color', [0.80 0.47 0.65]);
plot(T.t, T.gamma, 'Color', [0.84 0.37 0.00]);
ylabel('Angle (deg)'); grid on;
legend('Pitch', 'Camber', 'Yaw', 'Location', 'best');

plot_wrench(T, 'nx', 'n_x (Nm)');
plot_wrench(T, 'ny', 'n_y (Nm)');
plot_wrench(T, 'nz', 'n_z (Nm)');
xlabel(tl, 'Time (s)');

function plot_wrench(T, axis_name, axis_label)
nexttile;
plot(T.t, T.([axis_name '_measured']), 'k-'); hold on;
plot(T.t, T.([axis_name '_cad']), 'Color', [0.84 0.37 0.00]);
plot(T.t, T.([axis_name '_cad_fit']), 'Color', [0.00 0.45 0.74]);
ylabel(axis_label); grid on;
legend('Measured', 'CAD', 'CAD fit', 'Location', 'best');
end
