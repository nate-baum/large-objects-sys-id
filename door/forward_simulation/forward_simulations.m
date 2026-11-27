function S = forward_simulations(model_variant)
% Run door forward simulations for one of the four fitted models.

addpath('door/forward_simulation/helpers');

if strcmp(model_variant, 'cubic_zoned')

    model_file = 'door/results/m1.mat';
    data_file = 'door/results/door_test_data_cubic_zoned.mat';
    output_file = 'door/results/forward_simulation_cubic_zoned.mat';

elseif strcmp(model_variant, 'linear_zoned')

    model_file = 'door/results/m2.mat';
    data_file = 'door/results/door_test_data_linear_zoned.mat';
    output_file = 'door/results/forward_simulation_linear_zoned.mat';

elseif strcmp(model_variant, 'cubic_constant')

    model_file = 'door/results/m3.mat';
    data_file = 'door/results/door_test_data_cubic_constant.mat';
    output_file = 'door/results/forward_simulation_cubic_constant.mat';

elseif strcmp(model_variant, 'linear_constant')

    model_file = 'door/results/m4.mat';
    data_file = 'door/results/door_test_data_linear_constant.mat';
    output_file = 'door/results/forward_simulation_linear_constant.mat';
    
end

load(data_file, 'D_test');
load(model_file, 'm');

% points where we cross 40 deg
t0 = [176, 417, 640, 930, 1073, 1218, 1873, 1983, 2166, 2423];

dt       = 0.01;
horizons = [0.25 0.5 1.0 2.0 5.0];

N = round(max(horizons) / dt) + 1; % 5 sec max horizon

for k = 1:length(t0)

    % compute start and stop of forward simulation
    start = t0(k);
    stop  = start + N - 1;

    S(k) = init_S(D_test.tau_ext(start:stop), dt, D_test.q1(start:stop), D_test.q1_dot(start:stop), t0(k), D_test.t(start:stop));

    % run forward sim from t0 for 5 sec
    S(k) = forward_simulation(m, S(k));

end

q1_rms      = zeros(length(S), length(horizons));
q1_dot_rms  = zeros(length(S), length(horizons));

for k = 1:length(S)
    for h = 1:length(horizons)

        % get indices for h time entry in horizons...
        H = 1:min(round(horizons(h) / dt) + 1, S(k).N);

        % compute RMS error for forward simulation k over indices H
        q1_rms(k, h)     = sqrt(mean(S(k).q1_error(H).^2));
        q1_dot_rms(k, h) = sqrt(mean(S(k).q1_dot_error(H).^2));

    end
end

% table
summary = table(horizons(:), rad2deg(mean(q1_rms, 1).'), rad2deg(std(q1_rms, 0, 1).'), ...
    rad2deg(mean(q1_dot_rms, 1).'), rad2deg(std(q1_dot_rms, 0, 1).'), ...
    'VariableNames', {'horizon_s','angle_rms_deg','angle_std_deg', ...
    'velocity_rms_deg_s','velocity_std_deg_s'});
disp(summary);

save(output_file, 'S');
end
