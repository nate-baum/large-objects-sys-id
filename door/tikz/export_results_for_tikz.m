%% Export current door and spring data for the legacy PGFPlots figure.
clear
clc

script_dir = fileparts(mfilename('fullpath'));
door_dir = fullfile(script_dir, '..');
results_dir = fullfile(door_dir, 'results');
output_dir = fullfile(script_dir, 'data');

addpath(door_dir);
addpath(fullfile(door_dir, 'run_regression', 'helpers'));
addpath(fullfile(door_dir, 'forward_simulation', 'helpers'));

data = load(fullfile(results_dir, 'door_test_data_cubic_zoned.mat'), 'D_test');
D_test = data.D_test;
data = load(fullfile(results_dir, 'door_qs_data.mat'), 'D_qs');
D_qs = data.D_qs;
data = load(fullfile(results_dir, 'R1.mat'), 'R');
R_cubic_zoned = data.R;
data = load(fullfile(results_dir, 'R2.mat'), 'R');
R_linear_zoned = data.R;
data = load(fullfile(results_dir, 'R4.mat'), 'R');
R_linear_constant = data.R;
data = load(fullfile(results_dir, 'forward_simulation_cubic_zoned.mat'), 'S');
S_cubic_zoned = data.S;
data = load(fullfile(results_dir, 'forward_simulation_linear_constant.mat'), 'S');
S_linear_constant = data.S;

if ~isfolder(output_dir)
    mkdir(output_dir);
end

%% Build one table containing every series consumed by combined.tex.
show_ids = [1, 4, 7, 10];
position_time = D_test.t.';
position_reference = rad2deg(D_test.q1).';
velocity_reference = rad2deg(D_test.q1_dot).';
torque_time = D_test.t.';
torque_reference = D_test.y.';
position_cubic = nan(size(position_time));
position_linear = nan(size(position_time));
velocity_cubic = nan(size(position_time));
velocity_linear = nan(size(position_time));
start_time = zeros(length(show_ids), 1);
start_cubic_position = zeros(length(show_ids), 1);
start_linear_position = zeros(length(show_ids), 1);
start_cubic_velocity = zeros(length(show_ids), 1);
start_linear_velocity = zeros(length(show_ids), 1);

for display_index = 1:length(show_ids)
    simulation_index = show_ids(display_index);
    indices = S_cubic_zoned(simulation_index).t0 + ...
        (0:length(S_cubic_zoned(simulation_index).t) - 1);
    position_cubic(indices) = rad2deg(S_cubic_zoned(simulation_index).q1);
    position_linear(indices) = rad2deg(S_linear_constant(simulation_index).q1);
    velocity_cubic(indices) = rad2deg(S_cubic_zoned(simulation_index).q1_dot);
    velocity_linear(indices) = rad2deg(S_linear_constant(simulation_index).q1_dot);
    start_time(display_index) = S_cubic_zoned(simulation_index).t(1);
    start_cubic_position(display_index) = rad2deg(S_cubic_zoned(simulation_index).q1(1));
    start_linear_position(display_index) = rad2deg(S_linear_constant(simulation_index).q1(1));
    start_cubic_velocity(display_index) = rad2deg(S_cubic_zoned(simulation_index).q1_dot(1));
    start_linear_velocity(display_index) = rad2deg(S_linear_constant(simulation_index).q1_dot(1));
end

variable_names = {'spring_opening_q2', 'spring_opening', ...
    'spring_closing_q2', 'spring_closing', 'spring_linear_q2', ...
    'spring_linear', 'spring_cubic_q2', 'spring_cubic', 'time', 'position_reference', ...
    'position_zoned_cubic', 'position_constant_linear', ...
    'velocity_reference', 'velocity_zoned_cubic', ...
    'velocity_constant_linear', 'torque_reference', 'torque_zoned_cubic', ...
    'torque_constant_linear', 'start_time', 'start_position_zoned', ...
    'start_position_constant', 'start_velocity_zoned', ...
    'start_velocity_constant'};
n_rows = max([numel(D_test.t), numel(D_qs.q2_opening), ...
    numel(D_qs.q2_closing), numel(R_cubic_zoned.q2_fit)]);
results = table('Size', [n_rows, numel(variable_names)], ...
    'VariableTypes', repmat({'double'}, 1, numel(variable_names)), ...
    'VariableNames', variable_names);
results{:,:} = NaN(n_rows, numel(variable_names));

results.spring_opening_q2(1:numel(D_qs.q2_opening)) = D_qs.q2_opening.';
results.spring_opening(1:numel(D_qs.tau_s_opening)) = D_qs.tau_s_opening.';
results.spring_closing_q2(1:numel(D_qs.q2_closing)) = D_qs.q2_closing.';
results.spring_closing(1:numel(D_qs.tau_s_closing)) = D_qs.tau_s_closing.';
results.spring_linear_q2(1:numel(R_linear_zoned.q2_fit)) = R_linear_zoned.q2_fit.';
results.spring_linear(1:numel(R_linear_zoned.tau_s_fit)) = R_linear_zoned.tau_s_fit.';
results.spring_cubic_q2(1:numel(R_cubic_zoned.q2_fit)) = R_cubic_zoned.q2_fit.';
results.spring_cubic(1:numel(R_cubic_zoned.tau_s_fit)) = R_cubic_zoned.tau_s_fit.';
results.time(1:numel(position_time)) = position_time;
results.position_reference(1:numel(position_reference)) = position_reference;
results.position_zoned_cubic(1:numel(position_cubic)) = position_cubic;
results.position_constant_linear(1:numel(position_linear)) = position_linear;
results.velocity_reference(1:numel(velocity_reference)) = velocity_reference;
results.velocity_zoned_cubic(1:numel(velocity_cubic)) = velocity_cubic;
results.velocity_constant_linear(1:numel(velocity_linear)) = velocity_linear;
results.torque_reference(1:numel(torque_reference)) = torque_reference;
results.torque_zoned_cubic(1:numel(R_cubic_zoned.f_test)) = R_cubic_zoned.f_test.';
results.torque_constant_linear(1:numel(R_linear_constant.f_test)) = R_linear_constant.f_test.';
results.start_time(1:numel(start_time)) = start_time;
results.start_position_zoned(1:numel(start_cubic_position)) = start_cubic_position;
results.start_position_constant(1:numel(start_linear_position)) = start_linear_position;
results.start_velocity_zoned(1:numel(start_cubic_velocity)) = start_cubic_velocity;
results.start_velocity_constant(1:numel(start_linear_velocity)) = start_linear_velocity;

writetable(results, fullfile(output_dir, 'door_results.csv'));

fprintf('Wrote current door PGFPlots CSV data.\n');
