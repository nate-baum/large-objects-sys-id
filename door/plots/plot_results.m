% Plot the same data used by the combined TikZ figure.

script_dir = fileparts(mfilename('fullpath'));
door_dir = fileparts(script_dir);
results_dir = fullfile(door_dir, 'results');
addpath(fullfile(door_dir, 'run_regression', 'helpers'));
addpath(fullfile(door_dir, 'forward_simulation', 'helpers'));

load(fullfile(results_dir, 'door_test_data_cubic_zoned.mat'), 'D_test');
load(fullfile(results_dir, 'door_qs_data.mat'), 'D_qs');
load(fullfile(results_dir, 'R1.mat'), 'R');
R_cubic_zoned = R;
load(fullfile(results_dir, 'R2.mat'), 'R');
R_linear_zoned = R;
load(fullfile(results_dir, 'R4.mat'), 'R');
R_linear_constant = R;
load(fullfile(results_dir, 'forward_simulation_cubic_zoned.mat'), 'S');
S_cubic_zoned = S;
load(fullfile(results_dir, 'forward_simulation_linear_constant.mat'), 'S');
S_linear_constant = S;


show_ids = [1, 4, 7, 10];

figure_handle = figure('Color', 'w');
layout = tiledlayout(4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile(layout);
plot(D_qs.q2_opening, D_qs.tau_s_opening, '.', 'Color', [0.93 0.60 0.00]);
hold on;
plot(D_qs.q2_closing, D_qs.tau_s_closing, '.', 'Color', [0.00 0.60 0.45]);
plot(R_linear_zoned.q2_fit, R_linear_zoned.tau_s_fit, '-', 'LineWidth', 1.5, 'Color', [0.35 0.65 0.90]);
plot(R_cubic_zoned.q2_fit, R_cubic_zoned.tau_s_fit, '-', 'LineWidth', 1.5, 'Color', [0.80 0.45 0.65]);
xlabel('q_2 (rad)');
ylabel('\tau_s (Nm)');
legend('Opening data', 'Closing data', 'Linear spring fit', 'Cubic spring fit');
grid on;

nexttile(layout);

plot(D_test.t, rad2deg(D_test.q1), 'k-');
hold on;

for simulation_index = show_ids
    plot(S_cubic_zoned(simulation_index).t, rad2deg(S_cubic_zoned(simulation_index).q1), 'Color', [0.00 0.45 0.75]);
    plot(S_linear_constant(simulation_index).t, rad2deg(S_linear_constant(simulation_index).q1), 'Color', [0.85 0.35 0.00]);
    plot(S_cubic_zoned(simulation_index).t(1), rad2deg(S_cubic_zoned(simulation_index).q1(1)), 'o', 'MarkerFaceColor', [0.00 0.45 0.75], 'MarkerEdgeColor', [0.85 0.35 0.00]);
end

xlabel('Time (s)');
ylabel('q_1 (deg)');
grid on;

nexttile(layout);

plot(D_test.t, rad2deg(D_test.q1_dot), 'k-');
hold on;

for simulation_index = show_ids
    plot(S_cubic_zoned(simulation_index).t, rad2deg(S_cubic_zoned(simulation_index).q1_dot), 'Color', [0.00 0.45 0.75]);
    plot(S_linear_constant(simulation_index).t, rad2deg(S_linear_constant(simulation_index).q1_dot), 'Color', [0.85 0.35 0.00]);
    plot(S_cubic_zoned(simulation_index).t(1), rad2deg(S_cubic_zoned(simulation_index).q1_dot(1)), 'o', 'MarkerFaceColor', [0.00 0.45 0.75], 'MarkerEdgeColor', [0.85 0.35 0.00]);
end

xlabel('Time (s)');
ylabel('dq_1/dt (deg/s)');
grid on;

nexttile(layout);

plot(D_test.t, D_test.y, 'k-');
hold on;

plot(D_test.t, R_cubic_zoned.f_test, 'Color', [0.00 0.45 0.75]);
plot(D_test.t, R_linear_constant.f_test, 'Color', [0.85 0.35 0.00]);

xlabel('Time (s)');
ylabel('\tau (Nm)');
grid on;
